// Host register file for lqr_system (map and field formats: docs/register_map.md).
//
// Bus: synchronous, 8-bit word address, 32-bit data. A write (we) takes effect on the rising
// edge that samples it. A read (re) registers rdata on the rising edge that samples it; rdata
// holds until the next read. W-bit registers read back sign-extended to 32 bits; a write
// keeps the low W bits (WP bits for X0). Unmapped addresses read 0 and ignore writes.
//
// Shadowing: K, XREF, UFF, UMIN, UMAX writes go to shadow registers (which are what reads
// return). A write to COMMIT (any value) marks them pending; on the next tick boundary
// (tick_start) all of them are copied to the active registers at once, before the controller
// samples them. A write landing on the same edge as tick_start stays pending for the tick
// after (the copy uses the values from before that edge).
//
// DIST: writing DIST[i] arms that thrust disturbance. On tick_start both armed values move to
// d_flat (used by the plant for that tick only) and the armed values clear to 0, unless a
// DIST write lands on that same edge (then it stays armed for the next tick).
//
// CTRL: bit0 RUN (level), bit1 STEP, bit2 SOFT_RESET, bit3 LOAD_X0, bit4 COMMIT_PENDING
// (read-only: 1 from a COMMIT write until the tick_start that copies shadow -> active; the
// host polls it before writing shadow registers again). STEP and LOAD_X0 are
// requests that stay set (and read back 1) until the sequencer consumes them: STEP on the
// next tick_start (any tick consumes a pending STEP), LOAD_X0 on load_ack. SOFT_RESET reads
// 0: writing it clears STATUS, TICK_COUNT, armed DIST and older STEP/LOAD_X0 requests on the
// write edge (the STEP/LOAD_X0/RUN bits of the same write still take effect), and pulses
// soft_rst for one cycle, which resets the sequencer, controller and plant (state -> 0).
// Configuration (shadow/active registers, pending COMMIT, X0) is kept.
//
// STATUS (sticky, write 1 to clear): bits 2:0 controller flags, bit3 plant sat, ORed in at
// every tick_end; bit4 overrun (a tick arrived while the previous one was still running).
// A flag set on the same edge as a clear write stays set.
//
// rst is synchronous, active high: all registers to their reset values (K/UFF/UMIN/UMAX from
// lqr_params.vh, everything else 0). Verilog-2001.
`include "lqr_params.vh"
module regfile #(
    parameter W  = `LQR_W,
    parameter WP = `LQR_WP
) (
    input                 clk,
    input                 rst,
    // host bus
    input      [7:0]      addr,
    input      [31:0]     wdata,
    input                 we,
    input                 re,
    output reg [31:0]     rdata,
    // sequencer
    input                 tick_start,   // tick accepted this cycle (tick boundary)
    input                 tick_end,     // tick finished this cycle
    input      [3:0]      tick_flags,   // {plant sat, controller flags[2:0]} of that tick
    input                 overrun,
    input                 load_ack,     // plant loads x0_flat this cycle
    input      [6*WP-1:0] x_flat,       // plant state (read-back)
    input      [2*W-1:0]  u_flat,       // last thrusts (read-back)
    output      [4:0]     status_o,     // STATUS register (LED tap)
    output                run,
    output                step_req,
    output                load_req,
    output reg            soft_rst,
    // active configuration
    output reg [12*W-1:0] k_flat,
    output reg [6*W-1:0]  xref_flat,
    output reg [2*W-1:0]  uff_flat,
    output reg [W-1:0]    umin,
    output reg [W-1:0]    umax,
    output reg [2*W-1:0]  d_flat,
    output reg [6*WP-1:0] x0_flat
);
    localparam [31:0] ID_VALUE = 32'h4C515201;

    localparam [7:0] A_CTRL = 8'h00, A_STATUS = 8'h01, A_TICK = 8'h02, A_ID = 8'h03,
                     A_K = 8'h10, A_XREF = 8'h20, A_UFF = 8'h26, A_UMIN = 8'h28,
                     A_UMAX = 8'h29, A_DIST = 8'h2A, A_COMMIT = 8'h2C, A_X0 = 8'h30,
                     A_X = 8'h38, A_U = 8'h3E;

    // synthesis translate_off
    initial begin
        if (W != `LQR_W || WP != `LQR_WP)
            $display("regfile: ERROR parameters differ from lqr_params.vh");
        if (WP > 32 || W > 32)
            $display("regfile: ERROR W=%0d / WP=%0d must be <= 32 (bus width)", W, WP);
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- registers
    reg            run_r, step_r, load_r, commit_r;
    reg  [4:0]     status;
    reg  [31:0]    tick_count;
    reg  [12*W-1:0] k_sh;
    reg  [6*W-1:0]  xref_sh;
    reg  [2*W-1:0]  uff_sh;
    reg  [W-1:0]    umin_sh, umax_sh;
    reg  [2*W-1:0]  d_arm;

    assign status_o = status;
    assign run      = run_r;
    assign step_req = step_r;
    assign load_req = load_r;

    // ---------------------------------------------------------------- write decode
    wire [7:0] off_k    = addr - A_K;
    wire [7:0] off_xref = addr - A_XREF;
    wire [7:0] off_uff  = addr - A_UFF;
    wire [7:0] off_dist = addr - A_DIST;
    wire [7:0] off_x0   = addr - A_X0;
    wire [7:0] off_x    = addr - A_X;
    wire [7:0] off_u    = addr - A_U;
    wire in_k    = (addr >= A_K)    && (addr < A_K + 8'd12);
    wire in_xref = (addr >= A_XREF) && (addr < A_XREF + 8'd6);
    wire in_uff  = (addr >= A_UFF)  && (addr < A_UFF + 8'd2);
    wire in_dist = (addr >= A_DIST) && (addr < A_DIST + 8'd2);
    wire in_x0   = (addr >= A_X0)   && (addr < A_X0 + 8'd6);
    wire in_x    = (addr >= A_X)    && (addr < A_X + 8'd6);
    wire in_u    = (addr >= A_U)    && (addr < A_U + 8'd2);

    wire we_ctrl   = we && (addr == A_CTRL);
    wire soft      = we_ctrl && wdata[2];
    wire [4:0] st_set = {overrun, tick_end ? tick_flags : 4'b0000};
    wire [4:0] st_clr = (we && addr == A_STATUS) ? wdata[4:0] : 5'b00000;

    always @(posedge clk) begin
        if (rst) begin
            run_r      <= 1'b0;
            step_r     <= 1'b0;
            load_r     <= 1'b0;
            commit_r   <= 1'b0;
            soft_rst   <= 1'b0;
            status     <= 5'b00000;
            tick_count <= 32'd0;
            k_sh       <= `LQR_K_RESET;
            k_flat     <= `LQR_K_RESET;
            xref_sh    <= {6*W{1'b0}};
            xref_flat  <= {6*W{1'b0}};
            uff_sh     <= `LQR_UFF;
            uff_flat   <= `LQR_UFF;
            umin_sh    <= `LQR_UMIN;
            umin       <= `LQR_UMIN;
            umax_sh    <= `LQR_UMAX;
            umax       <= `LQR_UMAX;
            d_arm      <= {2*W{1'b0}};
            d_flat     <= {2*W{1'b0}};
            x0_flat    <= {6*WP{1'b0}};
        end else begin
            // control / status
            soft_rst   <= soft;
            if (we_ctrl) run_r <= wdata[0];
            step_r     <= (we_ctrl && wdata[1]) || (step_r && !tick_start && !soft);
            load_r     <= (we_ctrl && wdata[3]) || (load_r && !load_ack && !soft);
            status     <= soft ? 5'b00000 : ((status & ~st_clr) | st_set);
            tick_count <= soft ? 32'd0 : tick_count + {31'd0, tick_end};
            commit_r   <= (we && addr == A_COMMIT) || (commit_r && !tick_start);

            // tick boundary: shadow -> active, armed disturbance -> this tick's d
            if (tick_start) begin
                if (commit_r) begin
                    k_flat    <= k_sh;
                    xref_flat <= xref_sh;
                    uff_flat  <= uff_sh;
                    umin      <= umin_sh;
                    umax      <= umax_sh;
                end
                d_flat <= d_arm;
            end
            if (tick_start || soft)
                d_arm <= {2*W{1'b0}};

            // host writes (after the clears above, so a same-edge write wins)
            if (we) begin
                if (in_k)    k_sh[off_k[3:0]*W +: W]       <= wdata[W-1:0];
                if (in_xref) xref_sh[off_xref[2:0]*W +: W] <= wdata[W-1:0];
                if (in_uff)  uff_sh[off_uff[0]*W +: W]     <= wdata[W-1:0];
                if (addr == A_UMIN) umin_sh <= wdata[W-1:0];
                if (addr == A_UMAX) umax_sh <= wdata[W-1:0];
                if (in_dist) d_arm[off_dist[0]*W +: W]     <= wdata[W-1:0];
                if (in_x0)   x0_flat[off_x0[2:0]*WP +: WP] <= wdata[WP-1:0];
            end
        end
    end

    // ---------------------------------------------------------------- read mux
    // sign extension to 32 bits without zero-width replications: {32{sign}, v} truncated
    function [31:0] sx_w;
        input [W-1:0] v;
        begin
            sx_w = {{32{v[W-1]}}, v};
        end
    endfunction
    function [31:0] sx_p;
        input [WP-1:0] v;
        begin
            sx_p = {{32{v[WP-1]}}, v};
        end
    endfunction

    reg [31:0] rd;
    always @* begin
        rd = 32'd0;
        if (addr == A_CTRL)        rd = {27'd0, commit_r, load_r, 1'b0, step_r, run_r};
        else if (addr == A_STATUS) rd = {27'd0, status};
        else if (addr == A_TICK)   rd = tick_count;
        else if (addr == A_ID)     rd = ID_VALUE;
        else if (in_k)             rd = sx_w(k_sh[off_k[3:0]*W +: W]);
        else if (in_xref)          rd = sx_w(xref_sh[off_xref[2:0]*W +: W]);
        else if (in_uff)           rd = sx_w(uff_sh[off_uff[0]*W +: W]);
        else if (addr == A_UMIN)   rd = sx_w(umin_sh);
        else if (addr == A_UMAX)   rd = sx_w(umax_sh);
        else if (in_dist)          rd = sx_w(d_arm[off_dist[0]*W +: W]);
        else if (in_x0)            rd = sx_p(x0_flat[off_x0[2:0]*WP +: WP]);
        else if (in_x)             rd = sx_p(x_flat[off_x[2:0]*WP +: WP]);
        else if (in_u)             rd = sx_w(u_flat[off_u[0]*W +: W]);
    end

    always @(posedge clk) begin
        if (rst)     rdata <= 32'd0;
        else if (re) rdata <= rd;
    end
endmodule

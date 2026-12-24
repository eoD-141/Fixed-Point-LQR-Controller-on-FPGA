// Board-side bus master of the DE10-Lite demo: turns the slide switches and KEY[1] into
// lqr_system register writes, so the demo flies without a PC. Register map: docs/register_map.md.
//
//   sw[1:0]  target px   01: +0.75 m   10: -0.75 m   00, 11: 0
//   sw[3:2]  target pz   01: +0.50 m   10: -0.50 m   00, 11: 0
//   sw[4]    kick type   0: roll push (d = +F, -F)   1: gust down (d = -F, -F)
//   sw[5]    slow motion 1: one tick every SLOW_DIV clocks (CTRL.STEP) instead of CTRL.RUN
//   sw[6]    controller off: K = 0, the drone flies on feed-forward thrust alone
//   key      1 while pressed: one kick of KICK_TICKS ticks, F = 0.25 N per rotor
//
// Inputs are synchronised and must be stable for DEB clocks before they count.
//
// Bus: the UART bridge has no wait state, so it always wins. This block holds req (with
// addr / wdata / wr) until a cycle with gnt = 1. A read captures rdata the cycle after gnt.
//
// Jobs, in priority order, one at a time:
//   MODE  slow switch changed (or reset): CTRL = RUN or 0
//   TICK  after every tick: re-arm DIST[0..1] while a kick lasts (DIST acts for one tick),
//         read U[0..1] for the display; then, if a switch changed (or reset), write K, XREF and
//         COMMIT and clear STATUS, or, while the reference is still moving, XREF and COMMIT.
//         All shadow writes happen here, right after a tick, so they are complete long before
//         the next one copies them (register map, "Shadowing").
//   STEP  slow-motion timer expired: CTRL = STEP
//   KICK  key pressed: clear the sticky STATUS flags, start the kick at the next tick
//
// Reference ramp: XREF does not jump to a new target, it moves there by at most RAMP per axis
// and tick (1.5 m/s). A jump of 1.5 m makes the LQR ask for a tilt of about 1 rad, far outside
// the linear model it is designed on; a new command in such a turn can tip the drone over for
// good (tests/test_demo_flights.py). tgt_px / tgt_pz are the final target, for the display.
// The PC can use the bus at any time; the last write wins. rst: synchronous, active high.
// Verilog-2001.
`include "lqr_params.vh"
module demo_ctrl #(
    parameter W          = `LQR_W,
    parameter FS         = `LQR_FS,
    parameter FU         = `LQR_FU,
    parameter DEB        = 500000,      // 10 ms at 50 MHz
    parameter SLOW_DIV   = 500000,      // slow motion: 10 ms per 1 ms tick (10x slower)
    parameter KICK_TICKS = 20,
    parameter RAMP       = (3 << (FS - 1)) / 1000   // 1.5 mm per tick, frac FS
) (
    input               clk,
    input               rst,
    input      [6:0]    sw,             // asynchronous
    input               key,            // asynchronous, active high
    input               tick_done,
    // register bus master
    output              req,
    input               gnt,
    output              wr,             // 1: write, 0: read
    output reg [7:0]    addr,
    output reg [31:0]   wdata,
    input      [31:0]   rdata,
    // display taps
    output reg signed [W-1:0] tgt_px,
    output reg signed [W-1:0] tgt_pz,
    output reg [2*W-1:0] u_flat,
    output              kick_on,
    output              slow,
    output              ctl_off,
    output reg          target_new      // 1-cycle pulse: target changed (display clears its trail)
);
    localparam [7:0] A_CTRL = 8'h00, A_STATUS = 8'h01, A_K = 8'h10, A_XREF = 8'h20,
                     A_DIST = 8'h2A, A_COMMIT = 8'h2C, A_U = 8'h3E;
    localparam [31:0] CTRL_RUN = 32'd1, CTRL_STEP = 32'd2;
    localparam signed [W-1:0] PX_T = 3 << (FS - 2);     // 0.75 m
    localparam signed [W-1:0] PZ_T = 1 << (FS - 1);     // 0.50 m
    localparam signed [W-1:0] KF   = 1 << (FU - 2);     // 0.25 N
    localparam signed [W-1:0] KFN  = -(1 << (FU - 2));
    localparam [12*W-1:0] K_DEF = `LQR_K_RESET;

    // ---------------------------------------------------------------- synchronise + debounce
    reg [7:0]  s0 = 8'd0, s1 = 8'd0, cand = 8'd0, stable = 8'd0;
    reg [31:0] deb = 32'd0;
    always @(posedge clk) begin
        s0 <= {key, sw};
        s1 <= s0;
        if (rst) begin
            cand   <= 8'd0;
            stable <= 8'd0;
            deb    <= 32'd0;
        end else if (s1 != cand) begin
            cand <= s1;
            deb  <= 32'd0;
        end else if (deb == DEB - 1)
            stable <= cand;
        else
            deb <= deb + 32'd1;
    end
    wire [3:0] tsel   = stable[3:0];
    wire       gust   = stable[4];
    wire       key_db = stable[7];
    assign     slow    = stable[5];
    assign     ctl_off = stable[6];

    // ---------------------------------------------------------------- requests
    localparam [2:0] J_IDLE = 3'd0, J_MODE = 3'd1, J_TICK = 3'd2, J_STEP = 3'd3,
                     J_KICK = 3'd4;
    reg [2:0]  job;
    reg [4:0]  idx;                     // step within the job
    reg        capt, capt_i;            // a read was granted last cycle; element
    reg        mode_req, tick_req, step_req, kick_req, cfg_req, cfg_now;
    reg        slow_q, key_q;
    reg [4:0]  cfg_q;
    reg signed [W-1:0] ref_px, ref_pz;  // moving reference
    reg [31:0] slow_cnt;
    reg [15:0] kick_left;
    assign kick_on = (kick_left != 16'd0);

    assign req = (job != J_IDLE);
    // TICK steps: 0-1 DIST, 2-3 read U, 4-15 K, 16-21 XREF, 22 COMMIT, 23 clear STATUS
    localparam [4:0] T_U = 5'd2, T_K = 5'd4, T_XREF = 5'd16, T_COMMIT = 5'd22, T_STATUS = 5'd23;
    assign wr  = !((job == J_TICK) && (idx == T_U || idx == T_U + 5'd1));
    wire   moving = (ref_px != tgt_px) || (ref_pz != tgt_pz);
    wire [4:0] k_i = idx - T_K;
    wire [4:0] r_i = idx - T_XREF;

    // one ramp step towards the target
    function signed [W-1:0] ramp;
        input signed [W-1:0] v, target;
        reg   signed [W:0]   d;
        begin
            d    = target - v;
            ramp = (d > RAMP) ? v + RAMP : (d < -RAMP) ? v - RAMP : target;
        end
    endfunction

    always @* begin
        addr  = A_CTRL;
        wdata = 32'd0;
        case (job)
            J_MODE: wdata = slow ? 32'd0 : CTRL_RUN;
            J_STEP: wdata = CTRL_STEP;
            J_KICK: begin addr = A_STATUS; wdata = 32'h1F; end
            J_TICK:
                if (idx < T_U) begin
                    addr  = A_DIST + {7'd0, idx[0]};
                    wdata = (idx[0] || gust) ? sx(KFN) : sx(KF);
                end else if (idx < T_K)
                    addr  = A_U + {7'd0, idx[0]};
                else if (idx < T_XREF) begin
                    addr  = A_K + {3'd0, k_i};
                    wdata = ctl_off ? 32'd0 : sx(K_DEF[k_i*W +: W]);
                end else if (idx < T_COMMIT) begin
                    addr  = A_XREF + {3'd0, r_i};
                    wdata = (r_i == 5'd0) ? sx(ref_px) : (r_i == 5'd1) ? sx(ref_pz) : 32'd0;
                end else if (idx == T_COMMIT) begin
                    addr  = A_COMMIT;
                    wdata = 32'd1;
                end else begin
                    addr  = A_STATUS;
                    wdata = 32'h1F;
                end
            default: ;
        endcase
    end

    function [31:0] sx;
        input [W-1:0] v;
        begin
            sx = {{32{v[W-1]}}, v};
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            job        <= J_IDLE;
            idx        <= 5'd0;
            capt       <= 1'b0;
            capt_i     <= 1'b0;
            mode_req   <= 1'b1;
            tick_req   <= 1'b0;
            step_req   <= 1'b0;
            kick_req   <= 1'b0;
            cfg_req    <= 1'b1;
            slow_q     <= 1'b0;
            key_q      <= 1'b0;
            cfg_q      <= 5'd0;
            cfg_now    <= 1'b0;
            ref_px     <= {W{1'b0}};
            ref_pz     <= {W{1'b0}};
            slow_cnt   <= 32'd0;
            kick_left  <= 16'd0;
            tgt_px     <= {W{1'b0}};
            tgt_pz     <= {W{1'b0}};
            u_flat     <= {2*W{1'b0}};
            target_new <= 1'b0;
        end else begin
            // one job at a time; a step completes when the bus is granted
            capt   <= req && gnt && !wr;
            capt_i <= idx[0];
            if (capt) u_flat[capt_i*W +: W] <= rdata[W-1:0];

            if (job == J_IDLE) begin
                idx <= 5'd0;
                if (mode_req) begin
                    job <= J_MODE;
                    mode_req <= 1'b0;
                end else if (tick_req) begin
                    job <= J_TICK;
                    tick_req <= 1'b0;
                    if (kick_on) kick_left <= kick_left - 16'd1;
                    else         idx <= T_U;           // no kick: only read U
                end else if (step_req) begin
                    job <= J_STEP;
                    step_req <= 1'b0;
                end else if (kick_req) begin
                    job <= J_KICK;
                    kick_req  <= 1'b0;
                    kick_left <= KICK_TICKS;
                end
            end else if (gnt) begin
                if (job != J_TICK) job <= J_IDLE;
                else if (idx == T_U + 5'd1) begin
                    ref_px  <= ramp(ref_px, tgt_px);
                    ref_pz  <= ramp(ref_pz, tgt_pz);
                    cfg_now <= cfg_req;
                    cfg_req <= 1'b0;
                    if (cfg_req)     idx <= T_K;
                    else if (moving) idx <= T_XREF;
                    else             job <= J_IDLE;
                end
                else if (idx == T_XREF + 5'd1 && !cfg_now) idx <= T_COMMIT;
                else if (idx == T_COMMIT && !cfg_now)      job <= J_IDLE;
                else if (idx == T_STATUS)                  job <= J_IDLE;
                else                                       idx <= idx + 5'd1;
            end

            // events (after the job logic, so an event on the same edge is never lost)
            if (tick_done) tick_req <= 1'b1;
            slow_q <= slow;
            if (slow != slow_q) mode_req <= 1'b1;
            if (!slow) begin                    // a STEP write would also clear CTRL.RUN
                slow_cnt <= 32'd0;
                step_req <= 1'b0;
            end else if (slow_cnt == SLOW_DIV - 1) begin
                slow_cnt <= 32'd0;
                step_req <= 1'b1;
            end else
                slow_cnt <= slow_cnt + 32'd1;
            key_q <= key_db;
            if (key_db && !key_q) kick_req <= 1'b1;
            cfg_q <= {ctl_off, tsel};
            if ({ctl_off, tsel} != cfg_q) cfg_req <= 1'b1;
            target_new <= (tsel != cfg_q[3:0]);
            tgt_px <= (tsel[1:0] == 2'b01) ? PX_T : (tsel[1:0] == 2'b10) ? -PX_T : {W{1'b0}};
            tgt_pz <= (tsel[3:2] == 2'b01) ? PZ_T : (tsel[3:2] == 2'b10) ? -PZ_T : {W{1'b0}};
        end
    end
endmodule

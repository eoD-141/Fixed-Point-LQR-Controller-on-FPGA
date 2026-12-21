// Closed-loop LQR system: register file + tick generator + sequencer around lqr_core and
// a plant selected at build time (PLANT = 0: plant_linear, 1: plant_nonlinear). Once per tick:
//     x_c = plant_to_ctrl(x_p);  (u, flags) = lqr_core(x_c, active regs);
//     x_p = plant(x_p, u, d)   (plant_linear: hover thrust tied to `LQR_UHOVER (R1);
//                               plant_nonlinear: absolute thrusts F = u + d)
// bit-exact with model.twin.run_loop (PLANT=1: plant_step_fn=twin_nl.nl_plant_step). Register map: docs/register_map.md, rtl/regfile.v.
//
// plant_to_ctrl: x_c_i = sat_W(round_shift(x_p_i, FP-FS)) (fxp_round_sat). Its saturation is
// not flagged (the twin has no flag for it); see docs/register_map.md.
//
// A tick starts on a tick_gen pulse (CTRL.RUN) or a pending CTRL.STEP, when the sequencer is
// idle and soft_rst is low. Sequence (edges counted from the edge that accepts the tick, A):
//   edge A                 IDLE -> CTRL. regfile: pending COMMIT copies shadow -> active,
//                          armed DIST -> this tick's d. A pending LOAD_X0 also loads here.
//   edge A+1               CTRL: lqr_core accepts start, snapshots x_c (from the plant state
//                          after edge A) and the active registers.
//   edge A+1+LAT_C         lqr_core done (u, flags valid in the following cycle)
//   edge A+2+LAT_C         plant_linear accepts start with that u and d
//   edge A+2+LAT_C+LAT_P   plant done (new x_p, sat valid in the following cycle)
//   edge A+3+LAT_C+LAT_P   tick_end: STATUS |= {sat, flags}, TICK_COUNT++, tick_done pulse
// TICK_LATENCY = LAT_C + LAT_P + 3 (edge A -> edge that raises tick_done), with
// LAT_C = 12/N_MAC + MUL_LAT + 2 + ((N_MAC >= 6) ? 1 : 0) and, for PLANT=0, LAT_P = 48 + MUL_LAT + 1
// (60 for the default build). For PLANT=1, LAT_P is plant_nonlinear's worst-case LATENCY =
// NRED + NC + 15 (NRED = angle-wrap steps for the worst theta, 3 at WP=32, FP=27; the plant's
// 4-stage multiply pipeline is fixed, so MUL_LAT does not change it: 42 by default), so
// TICK_LATENCY is then a worst case: a tick may finish earlier (n_w + NC + 15 for the actual
// wrap count n_w). Wait on tick_done (or use DIV >= TICK_LATENCY + 1), do not
// count cycles.
// The sequencer is idle again after that edge, so the next tick can be accepted one edge
// later: ticks are at least TICK_LATENCY + 1 cycles apart. With RUN, DIV must be at least
// TICK_LATENCY + 1; a tick_gen pulse that arrives while a tick is running is dropped and sets
// STATUS.OVERRUN (bit4). A STEP written while a tick is running waits (stays pending).
//
// status_o: STATUS register (docs/register_map.md); x_flat_o: plant state, element i at
// [i*WP +: WP]; both are read-only taps for the board top.
// tick_done: 1-cycle pulse after the edge that ends a tick (X, U, STATUS, TICK_COUNT updated).
// rst is synchronous, active high. Verilog-2001.
`include "lqr_params.vh"
module lqr_system #(
    parameter W       = `LQR_W,
    parameter FS      = `LQR_FS,
    parameter FK      = `LQR_FK,
    parameter FU      = `LQR_FU,
    parameter WP      = `LQR_WP,
    parameter FP      = `LQR_FP,
    parameter FA      = `LQR_FA,
    parameter FB      = `LQR_FB,
    parameter ROUND   = `LQR_ROUND,     // controller + plant_to_ctrl rounding
    parameter PROUND  = `LQR_PROUND,    // plant rounding
    parameter N_MAC   = 2,
    parameter MUL_LAT = 0,
    parameter DIV     = 50000,
    parameter PLANT   = 0               // 0: plant_linear, 1: plant_nonlinear (build-time)
) (
    input         clk,
    input         rst,
    input  [7:0]  addr,
    input  [31:0] wdata,
    input         we,
    input         re,
    output [31:0] rdata,
    output reg    tick_done,
    output [4:0]  status_o,         // STATUS register (board LEDs)
    output [6*WP-1:0] x_flat_o      // plant state, read-only tap (board display)
);
    localparam LAT_C        = 12 / N_MAC + MUL_LAT + 2 + ((N_MAC >= 6) ? 1 : 0);   // lqr_core LATENCY
    // plant_nonlinear worst-case wrap steps: ceil((2^(WP-1) - PI) / TWO_PI), 64-bit arithmetic
    localparam [63:0] NL_PI     = `LQR_NL_PI;
    localparam [63:0] NL_TWO_PI = `LQR_NL_TWO_PI;
    localparam [63:0] NL_NRED   = ((64'd1 << (WP - 1)) - NL_PI + NL_TWO_PI - 64'd1) / NL_TWO_PI;
    localparam LAT_P        = (PLANT == 0) ? 48 + MUL_LAT + 1                       // plant_linear LATENCY
                                           : NL_NRED + `LQR_NL_NC + 15;             // plant_nonlinear (worst case)
    localparam TICK_LATENCY = LAT_C + LAT_P + 3;            // see header
    localparam [2*W-1:0] UHOVER = `LQR_UHOVER;

    // synthesis translate_off
    initial begin
        if (DIV < TICK_LATENCY + 1)
            $display("lqr_system: WARNING DIV=%0d < TICK_LATENCY+1=%0d: RUN mode will overrun",
                     DIV, TICK_LATENCY + 1);
        if (PLANT != 0 && PLANT != 1)
            $display("lqr_system: ERROR PLANT=%0d must be 0 or 1", PLANT);
        if (FP < FS)
            $display("lqr_system: ERROR FP=%0d < FS=%0d", FP, FS);
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- wires
    wire            run, step_req, load_req, srst;
    wire [12*W-1:0] k_flat;
    wire [6*W-1:0]  xref_flat;
    wire [2*W-1:0]  uff_flat, d_flat;
    wire [W-1:0]    umin, umax;
    wire [6*WP-1:0] x0_flat, xp_flat;
    wire [6*W-1:0]  xc_flat;
    wire [2*W-1:0]  u_flat;
    wire [2:0]      c_flags;
    wire            c_busy, c_done, p_busy, p_done, p_sat;
    wire            tick;
    wire            sys_rst = rst | srst;

    // ---------------------------------------------------------------- sequencer
    localparam [1:0] S_IDLE = 2'd0, S_CTRL = 2'd1, S_CWAIT = 2'd2, S_PWAIT = 2'd3;
    reg [1:0] state;

    wire idle       = (state == S_IDLE) && !srst;
    wire go         = idle && (tick || step_req);
    wire load_ack   = idle && load_req;
    wire overrun    = tick && !srst && (state != S_IDLE);
    wire tick_end   = (state == S_PWAIT) && p_done && !srst;
    wire core_start = (state == S_CTRL);
    wire plant_start = (state == S_CWAIT) && c_done;

    always @(posedge clk) begin
        if (sys_rst) begin
            state     <= S_IDLE;
            tick_done <= 1'b0;
        end else begin
            tick_done <= 1'b0;
            case (state)
                S_IDLE:  if (go) state <= S_CTRL;
                S_CTRL:  state <= S_CWAIT;
                S_CWAIT: if (c_done) state <= S_PWAIT;
                default: if (p_done) begin
                             state     <= S_IDLE;
                             tick_done <= 1'b1;
                         end
            endcase
        end
    end

    // ---------------------------------------------------------------- blocks
    regfile #(.W(W), .WP(WP)) u_rf (
        .clk(clk), .rst(rst),
        .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata),
        .tick_start(go), .tick_end(tick_end), .tick_flags({p_sat, c_flags}),
        .overrun(overrun), .load_ack(load_ack),
        .x_flat(xp_flat), .u_flat(u_flat), .status_o(status_o),
        .run(run), .step_req(step_req), .load_req(load_req), .soft_rst(srst),
        .k_flat(k_flat), .xref_flat(xref_flat), .uff_flat(uff_flat),
        .umin(umin), .umax(umax), .d_flat(d_flat), .x0_flat(x0_flat));

    tick_gen #(.DIV(DIV)) u_tick (.clk(clk), .rst(sys_rst), .en(run), .tick(tick));

    assign x_flat_o = xp_flat;

    // plant (WP, FP) -> controller (W, FS), as twin.plant_to_ctrl
    genvar gi;
    generate
        for (gi = 0; gi < 6; gi = gi + 1) begin : g_p2c
            wire unused_sat;
            fxp_round_sat #(.IN_W(WP), .SHIFT(FP - FS), .OUT_W(W), .ROUND(ROUND)) u_p2c (
                .din(xp_flat[gi*WP +: WP]), .dout(xc_flat[gi*W +: W]), .sat(unused_sat));
        end
    endgenerate

    lqr_core #(.W(W), .FS(FS), .FK(FK), .FU(FU), .N_MAC(N_MAC), .ROUND(ROUND),
               .MUL_LAT(MUL_LAT)) u_core (
        .clk(clk), .rst(sys_rst), .start(core_start),
        .x_flat(xc_flat), .xref_flat(xref_flat), .k_flat(k_flat), .uff_flat(uff_flat),
        .umin(umin), .umax(umax),
        .busy(c_busy), .done(c_done), .u_flat(u_flat), .flags(c_flags));

    generate
        if (PLANT == 0) begin : g_plant
            plant_linear #(.W(W), .WP(WP), .FP(FP), .FA(FA), .FB(FB), .FU(FU), .ROUND(PROUND),
                           .MUL_LAT(MUL_LAT)) u_plant (
                .clk(clk), .rst(sys_rst), .start(plant_start), .load(load_ack),
                .x_init_flat(x0_flat), .u_flat(u_flat), .uhover_flat(UHOVER), .d_flat(d_flat),
                .busy(p_busy), .done(p_done), .x_flat(xp_flat), .sat(p_sat));
        end else begin : g_plant
            plant_nonlinear #(.W(W), .WP(WP), .FP(FP), .FA(FA), .FB(FB), .FU(FU), .ROUND(PROUND),
                              .MUL_LAT(MUL_LAT)) u_plant (
                .clk(clk), .rst(sys_rst), .start(plant_start), .load(load_ack),
                .x_init_flat(x0_flat), .u_flat(u_flat), .uhover_flat(UHOVER), .d_flat(d_flat),
                .busy(p_busy), .done(p_done), .x_flat(xp_flat), .sat(p_sat));
        end
    endgenerate
endmodule

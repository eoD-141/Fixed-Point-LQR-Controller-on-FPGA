// Nonlinear planar-quadrotor plant, x = [px,pz,th,vx,vz,w], absolute thrusts F = u + d.
// Bit-exact with model.twin_nl.nl_plant_step (see its docstring for the arithmetic contract):
//   F_j = u_j + d_j;  S = F_0 + F_1;  D = F_0 - F_1                exact, frac FU, W+2 bits
//   th -> wrap to [-PI, PI] (+-TWO_PI per step) -> fold to [-PI/2, PI/2] -> (t, neg)
//   (sn, cs) = cordic(t << (FC-FP)), cs negated if neg              frac FC
//   op0  Sm  = sat(rs(KTM*S,  FTM+FU-FP))
//   op1  dw  = sat(rs(KTLI*D, FTLI+FU-FP))
//   op2  dvx = sat(-rs(Sm*sn, FC))
//   op3  dvz = sat(rs(Sm*cs, FC) - TG)
//   op4..6 (p,v,dv) = (0,3,dvx), (1,4,dvz), (2,5,dw):
//        h = x[v] + rs(dv, 1);  x'[p] = sat(x[p] + rs(KTS*h, FTS))
//   commit  x'[p] (ops 4..6) and x'[v] = sat(x[v] + dv), all six at once.
// rs = round_shift with ROUND (1: add 2^(s-1) then >>>, half toward +inf; 0: >>>, floor);
// sat = saturate to WP bits; every sat ORs into the sat output. The ops are numbered as
// above; the pipeline issues them in dependence order (see "Pipeline"), which differs from
// the twin's listing only where the ops are independent.
//
// Formats (signed two's complement): x  Q(WP).FP;  u, d  Q(W).FU;  KTM, KTLI, KTS, TG, PI,
// HALF_PI, TWO_PI, ATAN, CINV  WP-bit words with the fractions `LQR_NL_FTM, `LQR_NL_FTLI,
// `LQR_NL_FTS, FP (TG, PI, HALF_PI, TWO_PI) and `LQR_NL_FC (ATAN, CINV). TWO_PI is the
// rounded 2*pi (= 2*PI + 1 LSB at FP=27), not PI << 1: the wrap uses `LQR_NL_TWO_PI.
// All constants are taken from lqr_params.vh (`LQR_NL_*), not bus-loadable. The parameters W,
// WP, FP, FA, FB, FU, ROUND default to the header's values and MUST match it (a simulation-
// only check reports mismatches); FA and FB are unused and kept for parameter-list parity
// with plant_linear, as is the uhover_flat port.
//
// Ports (same as plant_linear): element i of a flat vector is at [i*w +: w] (w = WP for x,
// W for u/uhover/d).
//   uhover_flat  unused (absolute thrusts; no hover offset).
//   load      while idle, x <= x_init_flat, sat <= 0 (takes priority over start; ignored while busy).
//   start     while idle, snapshots S, D (from u, d) and th, and begins a step; ignored while busy.
//   x_flat    current plant state; changes only on the done edge, a load, or reset.
//   done      1-cycle pulse on the edge that commits x_flat.
//   sat       set when any saturation of the step clamped; cleared when a step starts or on
//             load, held otherwise.
// rst is synchronous, active high, aborts a step in progress (busy, done, x, sat -> 0; the
// CORDIC is reset too).
//
// Datapath: one cordic_sincos (WC = WP) and ONE fxp_mul #(WP, WP+1, LAT=2), shared by the
// seven products through a fixed 4-stage pipeline (see "Pipeline" below). Operand A (WP bits)
// is KTM, KTLI, Sm or KTS. Operand B is WP+1 bits, the minimum that is exact for every
// product: S, D are W+2 <= WP+1 bits; sn and the (possibly negated) cs are within
// +-(2^FC + a few LSB) < 2^(WP-1); h = x[v] + rs(dv,1) is WP+1 bits (|x[v]| <= 2^(WP-1),
// |rs(dv,1)| <= 2^(WP-2)). The product is PW = 2*WP+1 bits.
// Widths (no intermediate wraps):
//   rs(prod, s)          PW+1 bits (fxp_round_sat with OUT_W >= IN_W+1: never clamps)
//   pre-sat value        EW = PW+2 bits (one more for -rs, rs - TG, x[p] + rs), then sat to WP.
//                        This is wider than needed (nl-widths: rs(Sm*sn, FC) - TG and -rs
//                        need WP+1 bits; KTM*S, KTLI*D after the shift can exceed WP at large
//                        W), but exact by construction for every format.
//   h                    WP+1 bits;   x[v] + dv   WP+1 bits, then sat to WP.
//   wrap: t - TWO_PI only when t > PI, t + TWO_PI only when t < -PI, so t stays in WP bits.
//   fold/CORDIC input: |t| <= HALF_PI, so |t << (FC-FP)| < 2^(FC+1) <= 2^(WP-1) (FC <= WP-2).
//
// Pipeline (timing closure at 50 MHz on MAX 10 for every MUL_LAT; the earlier design ran
// operand mux -> multiply -> round -> add -> saturate in one cycle at MUL_LAT = 0 and failed
// by 10 to 13 ns). An op issued in multiply-phase cycle m goes through four register stages:
//   I  cycle m     operand select (incl. h = x[v] + rs(dv,1)) -> fxp_mul input registers
//   M  cycle m+1   WP x (WP+1) multiply                       -> fxp_mul output register
//   R  cycle m+2   rs(prod, shift of the op)                  -> rs_r
//   Y  cycle m+3   post-op (-rs, rs - TG, x[p] + rs), sat      -> result register
// so a result can be used by an op issued in cycle m+4. A new op can issue every cycle; the
// fixed issue schedule only waits on true data dependences:
//   cycle  0  op0 Sm      1  op1 dw     4  op2 dvx (Sm)    5  op3 dvz (Sm)
//          6  op6 th (dw)               8  op4 px (dvx)    9  op5 pz (dvz)
// op5 is the last; its Y cycle (12) also commits x_flat, sat and done. Each op reads only the
// constant snapshot (x_r, S, D, sn, cs) and results registered at least 4 cycles earlier, so the
// order is free to differ from the twin's listing (every product and rounding is the same).
// The multiplier's own two registers are the input + output pair that Quartus can place in
// the embedded multiplier. MUL_LAT is NOT used by this module (kept for parameter-list parity
// with plant_linear, like FA and FB): the pipeline above is fixed.
//
// Timing (edges counted from the edge that accepts start, "edge 0"; n_w = number of wrap
// steps for this th, i.e. the iterations of twin_nl.reduce_angle's while loops):
//   edge 0                      snapshot S, D, t = th; state RED
//   edges 1..n_w                one wrap step (+-TWO_PI) per edge
//   edge n_w+1                  fold; neg registered; the CORDIC loads (its start edge)
//   edge n_w+1+NC               CORDIC done (sin, cos registered)
//   edge n_w+2+NC               state MUL; multiply-phase cycle 0 follows this edge
//   edge n_w+2+NC+(m+1)         end of multiply-phase cycle m (m = 0..12); m = 12 commits
//                               x_flat, sat and done.
// Step time (start edge -> done edge) = n_w + NC + 15.
// n_w <= NRED = ceil((2^(WP-1) - PI) / TWO_PI) (|th| <= 2^(WP-1-FP) rad; th = -2^(WP-1) is
// the worst case; 3 at WP=32, FP=27). The wrap loop is bounded by that range: it stops as soon
// as t is in [-PI, PI].
// LATENCY = NRED + NC + 15 is the worst case (42 at the default WP=32, FP=27, NC=24, for any
// MUL_LAT); done timing depends on th, so a user must wait for done.
// Verilog-2001.
`include "lqr_params.vh"
module plant_nonlinear #(
    parameter W       = `LQR_W,
    parameter WP      = `LQR_WP,
    parameter FP      = `LQR_FP,
    parameter FA      = `LQR_FA,
    parameter FB      = `LQR_FB,
    parameter FU      = `LQR_FU,
    parameter ROUND   = `LQR_PROUND,
    parameter MUL_LAT = 0
) (
    input                 clk,
    input                 rst,
    input                 start,
    input                 load,
    input  [6*WP-1:0]     x_init_flat,
    input  [2*W-1:0]      u_flat,
    input  [2*W-1:0]      uhover_flat,
    input  [2*W-1:0]      d_flat,
    output reg            busy,
    output reg            done,
    output [6*WP-1:0]     x_flat,
    output reg            sat
);
    // ---------------------------------------------------------------- constants
    localparam FTM  = `LQR_NL_FTM;
    localparam FTLI = `LQR_NL_FTLI;
    localparam FTS  = `LQR_NL_FTS;
    localparam FC   = `LQR_NL_FC;
    localparam NC   = `LQR_NL_NC;
    localparam signed [WP-1:0] KTM     = `LQR_NL_KTM;
    localparam signed [WP-1:0] KTLI    = `LQR_NL_KTLI;
    localparam signed [WP-1:0] KTS     = `LQR_NL_KTS;
    localparam signed [WP-1:0] TG      = `LQR_NL_TG;
    localparam signed [WP-1:0] PI      = `LQR_NL_PI;
    localparam signed [WP-1:0] HALF_PI = `LQR_NL_HALF_PI;
    localparam signed [WP-1:0] TWO_PI  = `LQR_NL_TWO_PI;

    localparam SH_M = FTM + FU - FP;            // op0 shift
    localparam SH_L = FTLI + FU - FP;           // op1 shift
    localparam SH_F = FC - FP;                  // angle alignment for the CORDIC

    localparam [63:0] PI64     = PI;            // PI, TWO_PI > 0: zero extension is exact
    localparam [63:0] TWO_PI64 = TWO_PI;
    localparam [63:0] NRED     = ((64'd1 << (WP - 1)) - PI64 + TWO_PI64 - 1) / TWO_PI64;
    localparam ML      = 2;                     // fxp_mul latency (input + output register)
    localparam NMC     = 13;                    // multiply-phase cycles (0..12, see header)
    localparam LATENCY = NRED + NC + 2 + NMC;   // = NRED + NC + 15

    localparam PW = 2 * WP + 1;                 // product width (WP x WP+1)
    localparam EW = PW + 2;                     // pre-sat width

    localparam [1:0] ST_RED = 2'd1, ST_COR = 2'd2, ST_MUL = 2'd3;

    // simulation-only checks (Verilog-2001 has no elaboration-time $error)
    // synthesis translate_off
    initial begin
        if (W != `LQR_W || WP != `LQR_WP || FP != `LQR_FP || FA != `LQR_FA || FB != `LQR_FB
            || FU != `LQR_FU || ROUND != `LQR_PROUND)
            $display("plant_nonlinear: ERROR parameters differ from lqr_params.vh");
        if (SH_M < 0 || SH_L < 0 || FTS < 0 || SH_F < 0)
            $display("plant_nonlinear: ERROR negative shift (FTM+FU-FP=%0d FTLI+FU-FP=%0d FTS=%0d FC-FP=%0d)",
                     SH_M, SH_L, FTS, SH_F);
        if (FC > WP - 2)
            $display("plant_nonlinear: ERROR FC=%0d must be <= WP-2 (CORDIC headroom)", FC);
        if (W + 2 > WP + 1)
            $display("plant_nonlinear: ERROR W+2=%0d exceeds multiplier operand B (WP+1)", W + 2);
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- state and snapshots
    reg  [6*WP-1:0]     x_r;
    reg  [1:0]          st;
    reg  signed [W+1:0] s_r, d_r;               // S, D (W+2 bits, exact)
    reg  signed [WP-1:0] t_r;                   // angle being wrapped
    reg                 neg_r;                  // cos must be negated
    reg  [3:0]          mc;                     // multiply-phase cycle 0..NMC-1
    reg  signed [WP-1:0] sm_r, dw_r, dvx_r, dvz_r, xn0_r, xn2_r;
    reg                 sat_acc;
    assign x_flat = x_r;

    wire signed [WP-1:0] x0 = x_r[0*WP +: WP], x1 = x_r[1*WP +: WP], x2 = x_r[2*WP +: WP];
    wire signed [WP-1:0] x3 = x_r[3*WP +: WP], x4 = x_r[4*WP +: WP], x5 = x_r[5*WP +: WP];

    // F_j = u_j + d_j (W+1 bits), S, D (W+2 bits): exact
    wire signed [W-1:0]  u0 = u_flat[0 +: W], u1 = u_flat[W +: W];
    wire signed [W-1:0]  e0 = d_flat[0 +: W], e1 = d_flat[W +: W];
    wire signed [W+1:0]  f0 = $signed(u0) + $signed(e0);
    wire signed [W+1:0]  f1 = $signed(u1) + $signed(e1);
    wire signed [W+1:0]  s_c = f0 + f1;
    wire signed [W+1:0]  d_c = f0 - f1;

    // ---------------------------------------------------------------- wrap / fold / CORDIC
    wire wrap_hi = (t_r > PI);
    wire wrap_lo = (t_r < -PI);
    wire fold_hi = (t_r > HALF_PI);
    wire fold_lo = (t_r < -HALF_PI);
    wire signed [WP-1:0] t_f = fold_hi ? PI - t_r : fold_lo ? -PI - t_r : t_r;
    wire signed [WP-1:0] z_c = t_f <<< SH_F;
    wire                 cor_start = (st == ST_RED) && !wrap_hi && !wrap_lo;

    wire signed [WP-1:0] sn, cs;
    wire                 cor_done;
    cordic_sincos #(.WC(WP), .NC(NC)) u_cordic (
        .clk(clk), .rst(rst), .start(cor_start), .z(z_c),
        .busy(), .done(cor_done), .sin(sn), .cos(cs));

    wire signed [WP:0] sn_e = sn;
    wire signed [WP:0] cs_e = cs;
    wire signed [WP:0] cs_n = neg_r ? -cs_e : cs_e;

    // ---------------------------------------------------------------- stage I: issue
    // fixed schedule (header "Pipeline"): op issued in multiply-phase cycle mc
    reg       iss_v;
    reg [2:0] iss_op;
    always @(*) begin
        iss_v  = 1'b1;
        case (mc)
            4'd0:    iss_op = 3'd0;     // Sm  = sat(rs(KTM*S))
            4'd1:    iss_op = 3'd1;     // dw  = sat(rs(KTLI*D))
            4'd4:    iss_op = 3'd2;     // dvx = sat(-rs(Sm*sn))       Sm from cycle 3
            4'd5:    iss_op = 3'd3;     // dvz = sat(rs(Sm*cs) - TG)
            4'd6:    iss_op = 3'd6;     // th' (h from dw, cycle 4)
            4'd8:    iss_op = 3'd4;     // px' (h from dvx, cycle 7)
            4'd9:    iss_op = 3'd5;     // pz' (h from dvz, cycle 8)
            default: begin iss_v = 1'b0; iss_op = 3'd0; end
        endcase
    end
    wire issue = busy && (st == ST_MUL) && iss_v;

    // h = x[v] + rs(dv, 1) for the issuing op (4: vx/dvx, 5: vz/dvz, 6: w/dw)
    reg  signed [WP-1:0] hv, hdv;
    always @(*) begin
        case (iss_op)
            3'd4:    begin hv = x3; hdv = dvx_r; end
            3'd5:    begin hv = x4; hdv = dvz_r; end
            default: begin hv = x5; hdv = dw_r;  end
        endcase
    end
    wire signed [WP:0] hdv_rs;
    fxp_round_sat #(.IN_W(WP), .SHIFT(1), .OUT_W(WP + 1), .ROUND(ROUND)) u_rs_h (
        .din(hdv), .dout(hdv_rs), .sat());
    wire signed [WP:0] hv_e = hv;
    wire signed [WP:0] h    = hv_e + hdv_rs;

    reg  signed [WP-1:0] op_a;
    reg  signed [WP:0]   op_b;
    always @(*) begin
        case (iss_op)
            3'd0:    begin op_a = KTM;  op_b = s_r;  end
            3'd1:    begin op_a = KTLI; op_b = d_r;  end
            3'd2:    begin op_a = sm_r; op_b = sn_e; end
            3'd3:    begin op_a = sm_r; op_b = cs_n; end
            default: begin op_a = KTS;  op_b = h;    end
        endcase
    end

    // ---------------------------------------------------------------- stage M: multiply
    // operands registered at the end of cycle m, product registered at the end of m+1
    wire signed [PW-1:0] prod;
    fxp_mul #(.WA(WP), .WB(WP + 1), .LAT(ML)) u_mul (.clk(clk), .a(op_a), .b(op_b), .p(prod));

    // op tags travelling with the data: v1/t1 in cycle m+1 (M), v2/t2 in m+2 (R), v3/t3 in m+3 (Y)
    reg       v1, v2, v3;
    reg [2:0] t1, t2, t3;

    // ---------------------------------------------------------------- stage R: round-shift
    wire signed [PW:0] rs_m, rs_l, rs_c, rs_s;
    fxp_round_sat #(.IN_W(PW), .SHIFT(SH_M), .OUT_W(PW + 1), .ROUND(ROUND)) u_rs_m (
        .din(prod), .dout(rs_m), .sat());
    fxp_round_sat #(.IN_W(PW), .SHIFT(SH_L), .OUT_W(PW + 1), .ROUND(ROUND)) u_rs_l (
        .din(prod), .dout(rs_l), .sat());
    fxp_round_sat #(.IN_W(PW), .SHIFT(FC), .OUT_W(PW + 1), .ROUND(ROUND)) u_rs_c (
        .din(prod), .dout(rs_c), .sat());
    fxp_round_sat #(.IN_W(PW), .SHIFT(FTS), .OUT_W(PW + 1), .ROUND(ROUND)) u_rs_s (
        .din(prod), .dout(rs_s), .sat());
    reg  signed [PW:0] rs_sel, rs_r;
    always @(*) begin
        case (t2)
            3'd0:         rs_sel = rs_m;
            3'd1:         rs_sel = rs_l;
            3'd2, 3'd3:   rs_sel = rs_c;
            default:      rs_sel = rs_s;
        endcase
    end

    // ---------------------------------------------------------------- stage Y: post-op, saturate
    wire signed [EW-1:0] rs_e = rs_r;
    wire signed [EW-1:0] tg_e = TG;
    reg  signed [EW-1:0] xp_e;                 // x[p] for ops 4..6
    always @(*) begin
        case (t3)
            3'd4:    xp_e = x0;
            3'd5:    xp_e = x1;
            default: xp_e = x2;
        endcase
    end
    reg  signed [EW-1:0] pre;
    always @(*) begin
        case (t3)
            3'd0, 3'd1: pre = rs_e;
            3'd2:       pre = -rs_e;
            3'd3:       pre = rs_e - tg_e;
            default:    pre = xp_e + rs_e;
        endcase
    end
    wire signed [WP-1:0] y;
    wire                 y_sat;
    fxp_round_sat #(.IN_W(EW), .SHIFT(0), .OUT_W(WP), .ROUND(ROUND)) u_sat (
        .din(pre), .dout(y), .sat(y_sat));

    // velocities x'[v] = sat(x[v] + dv), used at the commit (op 5's Y cycle)
    wire signed [WP:0] x3_e = x3, x4_e = x4, x5_e = x5;
    wire signed [WP:0] dvx_e = dvx_r, dvz_e = dvz_r, dw_e = dw_r;
    wire signed [WP:0] vx_s = x3_e + dvx_e, vz_s = x4_e + dvz_e, w_s = x5_e + dw_e;
    wire signed [WP-1:0] vx_n, vz_n, w_n;
    wire                 vx_sat, vz_sat, w_sat;
    fxp_round_sat #(.IN_W(WP + 1), .SHIFT(0), .OUT_W(WP), .ROUND(ROUND)) u_sat_vx (
        .din(vx_s), .dout(vx_n), .sat(vx_sat));
    fxp_round_sat #(.IN_W(WP + 1), .SHIFT(0), .OUT_W(WP), .ROUND(ROUND)) u_sat_vz (
        .din(vz_s), .dout(vz_n), .sat(vz_sat));
    fxp_round_sat #(.IN_W(WP + 1), .SHIFT(0), .OUT_W(WP), .ROUND(ROUND)) u_sat_w (
        .din(w_s), .dout(w_n), .sat(w_sat));

    // ---------------------------------------------------------------- control
    always @(posedge clk) begin
        if (rst) begin
            busy    <= 1'b0;
            done    <= 1'b0;
            sat     <= 1'b0;
            x_r     <= {6*WP{1'b0}};
            st      <= 2'd0;
            mc      <= 4'd0;
            v1      <= 1'b0;
            v2      <= 1'b0;
            v3      <= 1'b0;
            sat_acc <= 1'b0;
        end else begin
            done <= 1'b0;
            // pipeline tags (v* are only ever set inside a step; reset clears them)
            v1 <= issue;
            t1 <= iss_op;
            v2 <= v1;
            t2 <= t1;
            v3 <= v2;
            t3 <= t2;
            if (v2)
                rs_r <= rs_sel;
            if (!busy) begin
                if (load) begin
                    x_r <= x_init_flat;
                    sat <= 1'b0;
                end else if (start) begin
                    busy    <= 1'b1;
                    st      <= ST_RED;
                    s_r     <= s_c;
                    d_r     <= d_c;
                    t_r     <= x2;
                    sat     <= 1'b0;
                    sat_acc <= 1'b0;
                end
            end else begin
                case (st)
                    ST_RED: begin
                        if (wrap_hi)
                            t_r <= t_r - TWO_PI;
                        else if (wrap_lo)
                            t_r <= t_r + TWO_PI;
                        else begin
                            neg_r <= fold_hi | fold_lo;
                            st    <= ST_COR;
                        end
                    end
                    ST_COR: begin
                        if (cor_done) begin
                            st <= ST_MUL;
                            mc <= 4'd0;
                        end
                    end
                    default: begin                       // ST_MUL
                        mc <= mc + 1'b1;
                        if (v3) begin
                            sat_acc <= sat_acc | y_sat;
                            case (t3)
                                3'd0: sm_r  <= y;
                                3'd1: dw_r  <= y;
                                3'd2: dvx_r <= y;
                                3'd3: dvz_r <= y;
                                3'd4: xn0_r <= y;
                                3'd6: xn2_r <= y;
                                default: begin           // op 5 (last, cycle NMC-1): commit
                                    x_r  <= {w_n, vz_n, vx_n, xn2_r, y, xn0_r};
                                    sat  <= sat_acc | y_sat | vx_sat | vz_sat | w_sat;
                                    busy <= 1'b0;
                                    done <= 1'b1;
                                    st   <= 2'd0;
                                end
                            endcase
                        end
                    end
                endcase
            end
        end
    end
endmodule

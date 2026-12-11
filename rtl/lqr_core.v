// LQR controller datapath: u = clamp(sat_W(u_ff - v), u_min, u_max),
//   v_r = sat_W(round_shift(sum_i K_ri * e_i, FK+FS-FU)),  e_i = sat_W(x_i - xref_i).
// Bit-exact with model.twin.ctrl_step (see its docstring for the arithmetic contract).
//
// Formats (signed two's complement): x, xref, e  Q(W).FS;  K  Q(W).FK;
// u_ff, u_min, u_max, u  Q(W).FU.  ROUND=1: round half toward +inf, 0: floor.
//
// Ports: element i of a flat vector is at [i*W +: W]; K is row-major, K[r][i] at
// [(6*r+i)*W +: W]. All inputs (x, xref, K, u_ff, u_min, u_max) are snapshotted on the
// clock edge that accepts start, so they may change while busy. start is ignored while
// busy. done is a 1-cycle pulse; u_flat and flags hold their values until the next done.
// rst is synchronous, active high, and aborts a step in progress (busy, done, u_flat
// and flags go to 0).
//
// flags (same meaning as twin): bit0 some e_i saturated, bit1 some v_r or u_ff_r - v_r
// saturated, bit2 some u_r clamped to [u_min, u_max].
//
// MACs: N_MAC in {1,2,3,6,12} multiplier-accumulators; MAC m computes the L = 12/N_MAC
// products p = m*L + j (j = 0..L-1, one per cycle), p = 6*r + i, into its own row-r
// accumulator. Accumulators are 2W+3 bits, which holds any sum of six W x W products,
// so the partial sums are exact and are added exactly before the single rounding.
// MUL_LAT = latency of each fxp_mul in cycles (see fxp_mul.v for its register placement).
//
// Timing (cnt counts cycles after the edge that accepts start, "edge 0"):
//   cnt = 0..L-1                 operands of product j = cnt enter the multipliers
//   cnt = MUL_LAT..MUL_LAT+L-1   product j = cnt - MUL_LAT added at the cycle's end edge
//   cnt = L+MUL_LAT              v_r = round_sat(sum of partial accumulators) registered
//   cnt = L+MUL_LAT+1            u_r = clamp(sat(u_ff_r - v_r)) and flags registered, done
// LATENCY: done is high after edge LATENCY = 12/N_MAC + MUL_LAT + 2.
// Verilog-2001.
module lqr_core #(
    parameter W       = 18,
    parameter FS      = 13,
    parameter FK      = 17,
    parameter FU      = 16,
    parameter N_MAC   = 2,
    parameter ROUND   = 1,
    parameter MUL_LAT = 0
) (
    input                 clk,
    input                 rst,
    input                 start,
    input  [6*W-1:0]      x_flat,
    input  [6*W-1:0]      xref_flat,
    input  [12*W-1:0]     k_flat,
    input  [2*W-1:0]      uff_flat,
    input  [W-1:0]        umin,
    input  [W-1:0]        umax,
    output reg            busy,
    output reg            done,
    output reg [2*W-1:0]  u_flat,
    output reg [2:0]      flags
);
    localparam L       = 12 / N_MAC;           // products per MAC
    localparam LATENCY = L + MUL_LAT + 2;      // start edge -> done edge (see header)
    localparam AW      = 2 * W + 3;            // exact accumulator width
    localparam SH      = FK + FS - FU;         // accumulator -> thrust shift
    localparam CW      = 8;                    // cnt width: LATENCY must be < 256

    // simulation-only parameter checks (Verilog-2001 has no elaboration-time $error)
    // synthesis translate_off
    initial begin
        if (L * N_MAC != 12 || N_MAC < 1)
            $display("lqr_core: ERROR N_MAC=%0d must divide 12", N_MAC);
        if (SH < 0)
            $display("lqr_core: ERROR FK+FS-FU=%0d must be >= 0", SH);
        if (LATENCY >= (1 << CW))
            $display("lqr_core: ERROR LATENCY=%0d too large", LATENCY);
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- input snapshot
    // error e_i = sat_W(x_i - xref_i), computed combinationally and registered at start
    wire [6*W-1:0] e_in;
    wire [5:0]     e_sat;
    genvar gi;
    generate
        for (gi = 0; gi < 6; gi = gi + 1) begin : g_err
            wire signed [W-1:0] xi = x_flat[gi*W +: W];
            wire signed [W-1:0] ri = xref_flat[gi*W +: W];
            wire signed [W:0]   di = xi - ri;                 // exact in W+1 bits
            fxp_round_sat #(.IN_W(W+1), .SHIFT(0), .OUT_W(W), .ROUND(ROUND)) u_esat (
                .din(di), .dout(e_in[gi*W +: W]), .sat(e_sat[gi]));
        end
    endgenerate

    reg [6*W-1:0]  e_r;
    reg [12*W-1:0] k_r;
    reg [2*W-1:0]  uff_r;
    reg [W-1:0]    umin_r, umax_r;
    reg            ferr_r;               // flag bit0 of this step

    reg [CW-1:0]   cnt;

    // ---------------------------------------------------------------- MACs
    wire [N_MAC*AW-1:0] acc0_flat, acc1_flat;
    wire [CW-1:0] j_iss = (cnt < L) ? cnt : {CW{1'b0}};      // product being issued
    wire [CW-1:0] j_acc = cnt - MUL_LAT;                     // product being accumulated
    wire          acc_en = busy && (cnt >= MUL_LAT) && (cnt < L + MUL_LAT);

    genvar gm;
    generate
        for (gm = 0; gm < N_MAC; gm = gm + 1) begin : g_mac
            wire [CW-1:0] p_iss = gm * L + j_iss;                    // 0..11 = 6*r + i
            wire [CW-1:0] i_iss = (p_iss >= 6) ? p_iss - 6 : p_iss;  // state index i
            wire signed [W-1:0] k_op = k_r[p_iss*W +: W];
            wire signed [W-1:0] e_op = e_r[i_iss*W +: W];
            wire signed [2*W-1:0] prod;
            fxp_mul #(.WA(W), .WB(W), .LAT(MUL_LAT)) u_mul (
                .clk(clk), .a(k_op), .b(e_op), .p(prod));

            wire [CW-1:0] p_acc = gm * L + j_acc;
            wire          row1  = (p_acc >= 6);
            reg signed [AW-1:0] a0, a1;
            always @(posedge clk) begin
                if (rst || (start && !busy)) begin
                    a0 <= {AW{1'b0}};
                    a1 <= {AW{1'b0}};
                end else if (acc_en) begin
                    if (row1) a1 <= a1 + prod;
                    else      a0 <= a0 + prod;
                end
            end
            assign acc0_flat[gm*AW +: AW] = a0;
            assign acc1_flat[gm*AW +: AW] = a1;
        end
    endgenerate

    // ---------------------------------------------------------------- stage 1: v
    // exact sum of the partial accumulators (the true sum fits AW bits, so wrap-around
    // in intermediate terms cannot occur)
    reg signed [AW-1:0] sum0, sum1;
    integer m;
    always @* begin
        sum0 = {AW{1'b0}};
        sum1 = {AW{1'b0}};
        for (m = 0; m < N_MAC; m = m + 1) begin
            sum0 = sum0 + $signed(acc0_flat[m*AW +: AW]);
            sum1 = sum1 + $signed(acc1_flat[m*AW +: AW]);
        end
    end

    wire signed [W-1:0] v0_c, v1_c;
    wire                vs0, vs1;
    fxp_round_sat #(.IN_W(AW), .SHIFT(SH), .OUT_W(W), .ROUND(ROUND)) u_v0 (
        .din(sum0), .dout(v0_c), .sat(vs0));
    fxp_round_sat #(.IN_W(AW), .SHIFT(SH), .OUT_W(W), .ROUND(ROUND)) u_v1 (
        .din(sum1), .dout(v1_c), .sat(vs1));

    reg signed [W-1:0] v0_r, v1_r;
    reg                fv_r;            // v saturated (flag bit1 part)

    // ---------------------------------------------------------------- stage 2: u
    wire signed [W-1:0] uff0 = uff_r[0 +: W];
    wire signed [W-1:0] uff1 = uff_r[W +: W];
    wire signed [W:0]   d0 = uff0 - v0_r;
    wire signed [W:0]   d1 = uff1 - v1_r;
    wire signed [W-1:0] w0, w1;
    wire                ws0, ws1;
    fxp_round_sat #(.IN_W(W+1), .SHIFT(0), .OUT_W(W), .ROUND(ROUND)) u_w0 (
        .din(d0), .dout(w0), .sat(ws0));
    fxp_round_sat #(.IN_W(W+1), .SHIFT(0), .OUT_W(W), .ROUND(ROUND)) u_w1 (
        .din(d1), .dout(w1), .sat(ws1));

    wire signed [W-1:0] lo = umin_r;
    wire signed [W-1:0] hi = umax_r;
    wire lo0 = (w0 < lo), hi0 = (w0 > hi);
    wire lo1 = (w1 < lo), hi1 = (w1 > hi);
    wire [W-1:0] u0 = lo0 ? lo : (hi0 ? hi : w0);   // same priority as the twin
    wire [W-1:0] u1 = lo1 ? lo : (hi1 ? hi : w1);

    // ---------------------------------------------------------------- control
    always @(posedge clk) begin
        if (rst) begin
            busy   <= 1'b0;
            done   <= 1'b0;
            u_flat <= {2*W{1'b0}};
            flags  <= 3'b000;
            cnt    <= {CW{1'b0}};
            ferr_r <= 1'b0;
            fv_r   <= 1'b0;
            v0_r   <= {W{1'b0}};
            v1_r   <= {W{1'b0}};
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) begin
                    busy   <= 1'b1;
                    cnt    <= {CW{1'b0}};
                    e_r    <= e_in;
                    ferr_r <= |e_sat;
                    k_r    <= k_flat;
                    uff_r  <= uff_flat;
                    umin_r <= umin;
                    umax_r <= umax;
                end
            end else begin
                cnt <= cnt + 1'b1;
                if (cnt == L + MUL_LAT) begin
                    v0_r <= v0_c;
                    v1_r <= v1_c;
                    fv_r <= vs0 | vs1;
                end
                if (cnt == L + MUL_LAT + 1) begin
                    busy   <= 1'b0;
                    done   <= 1'b1;
                    u_flat <= {u1, u0};
                    flags  <= {lo0 | hi0 | lo1 | hi1, fv_r | ws0 | ws1, ferr_r};
                end
            end
        end
    end
endmodule

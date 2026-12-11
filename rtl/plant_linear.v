// Linear planar-quadrotor plant:  x[k+1] = Ad*x[k] + Bd*(u - u_hover + d),  x = [px,pz,th,vx,vz,w].
// Bit-exact with model.twin.plant_step (see its docstring for the arithmetic contract):
//   du_j   = u_j - u_hover_j + d_j                     exact, frac FU
//   acc_i  = sum_j Ad_ij*x_j + sum_j (Bd_ij*du_j) << SHB     exact, frac FA+FP,  SHB = FA+FP-FB-FU
//   x_i'   = sat_WP(round_shift(acc_i, FA))            frac FP
//
// Formats (signed two's complement): x  Q(WP).FP;  Ad  Q(WP).FA;  Bd  Q(WP).FB;
// u, d  Q(W).FU.  ROUND=1: round half toward +inf, 0: floor (the plant
// mode, `LQR_PROUND, independent of the controller's `LQR_ROUND).
//
// Ad, Bd and u_hover are constants taken from lqr_params.vh (`LQR_AD, `LQR_BD, and `LQR_UHOVER
// through the lqr_system wiring), not bus-loadable. The parameters W, WP, FP, FA, FB, FU, ROUND
// default to the header's values and MUST match it (a simulation-only check reports mismatches).
//
// Ports: element i of a flat vector is at [i*w +: w] (w = WP for x, W for u/uhover/d).
//   uhover_flat  the physical HOVER thrust u_hover (ruling R1), 2 x W; lqr_system ties it
//             to `LQR_UHOVER. It is NOT the tunable feed-forward register of the controller.
//   load      while idle, x <= x_init_flat, sat <= 0 (takes priority over start; ignored while busy).
//   start     while idle, snapshots u, uhover, d and begins a step; ignored while busy.
//   x_flat    current plant state; changes only on the done edge, a load, or reset.
//   done      1-cycle pulse on the edge that commits x_flat.
//   sat       set when any new state saturated to WP bits; cleared when a step starts or on
//             load, held otherwise.
// rst is synchronous, active high, aborts a step in progress (busy, done, x, sat -> 0).
//
// Datapath: ONE WPxWP multiplier (MUL_LAT cycles latency) and one accumulator. The 48
// products are issued one per cycle, row-major: product p = 8*r + j (row r = 0..5), j = 0..5
// Ad[r][j]*x[j]; j = 6,7 Bd[r][j-6]*du[j-6] (shifted left by SHB). The accumulator restarts at
// j = 0, so the finished row sum is rounded/saturated into a staging register in the cycle
// after its last product. New states are staged and all committed at once (the old x is needed
// by every row).
//
// Accumulator width AW = 2*WP + 4. Each |product| <= 2^(2WP-2) (both factors WP-bit signed), so
// the six Ad terms give <= 6*2^(2WP-2) < 2^(2WP+1). A Bd term is Bd (<= 2^(WP-1)) times du, and
// du = u - u_hover + d with three W-bit terms is within +-1.5*2^W < 2^(W+1) (W+2 bits), shifted
// by SHB: < 2^(WP+W+1+SHB). Total |acc| < 2^(2WP+1) + 2*2^(WP+W+1+SHB). The simulation check
// WP+W+SHB+3 <= AW makes the Bd part < 2^(AW-2), and 2^(2WP+1) = 2^(AW-3), so |acc| < 2^(AW-1):
// it fits AW signed bits. (Default W=18, WP=32: SHB=11, Bd bound 2^62 << 2^68.)
//
// Timing (cnt counts cycles after the edge that accepts start, "edge 0"):
//   cnt = 0..47                       product p = cnt issued to the multiplier
//   cnt = MUL_LAT..MUL_LAT+47         product q = cnt - MUL_LAT accumulated at the end of the cycle
//   cnt = MUL_LAT+8*(r+1)             row r (r<5) rounded into the staging register
//   cnt = MUL_LAT+48                  row 5 rounded; x_flat, sat and done registered
// LATENCY: done is high after edge LATENCY = 48 + MUL_LAT + 1 (start edge -> done edge).
// Verilog-2001.
`include "lqr_params.vh"
module plant_linear #(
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
    localparam LATENCY = 48 + MUL_LAT + 1;
    localparam AW      = 2 * WP + 4;            // exact accumulator width (see header)
    localparam SHB     = FA + FP - FB - FU;     // Bd*du alignment shift
    localparam CW      = 8;                     // cnt width: LATENCY must be < 256

    localparam [36*WP-1:0] AD = `LQR_AD;
    localparam [12*WP-1:0] BD = `LQR_BD;

    // simulation-only checks (Verilog-2001 has no elaboration-time $error)
    // synthesis translate_off
    initial begin
        if (W != `LQR_W || WP != `LQR_WP || FP != `LQR_FP || FA != `LQR_FA || FB != `LQR_FB
            || FU != `LQR_FU || ROUND != `LQR_PROUND)
            $display("plant_linear: ERROR parameters differ from lqr_params.vh");
        if (SHB < 0)
            $display("plant_linear: ERROR FA+FP-FB-FU=%0d must be >= 0", SHB);
        if (WP < W + 2)
            $display("plant_linear: ERROR WP=%0d must be >= W+2 (du width)", WP);
        if (WP + W + SHB + 3 > AW)
            $display("plant_linear: ERROR accumulator too narrow for Bd terms");
        if (LATENCY >= (1 << CW))
            $display("plant_linear: ERROR LATENCY=%0d too large", LATENCY);
    end
    // synthesis translate_on

    // ---------------------------------------------------------------- state and snapshots
    reg  [6*WP-1:0] x_r;
    reg  [2*WP-1:0] du_r;                    // du_j sign-extended to WP bits
    reg  [6*WP-1:0] xn_r;                    // staged new state (rows 0..4)
    reg             sat_acc;
    reg  [CW-1:0]   cnt;
    assign x_flat = x_r;

    // du = u - u_hover + d, exact: three W-bit terms need W+2 bits
    wire signed [W-1:0] u0 = u_flat[0 +: W],   u1 = u_flat[W +: W];
    wire signed [W-1:0] h0 = uhover_flat[0 +: W], h1 = uhover_flat[W +: W];
    wire signed [W-1:0] e0 = d_flat[0 +: W],   e1 = d_flat[W +: W];
    wire signed [WP-1:0] du0_c = $signed(u0) - $signed(h0) + $signed(e0);
    wire signed [WP-1:0] du1_c = $signed(u1) - $signed(h1) + $signed(e1);

    // ---------------------------------------------------------------- multiplier
    wire [CW-1:0] p_iss = (cnt < 48) ? cnt : {CW{1'b0}};
    wire [2:0]    r_iss = p_iss[5:3];
    wire [2:0]    j_iss = p_iss[2:0];
    wire          isb   = (j_iss >= 6);                       // Bd term
    wire [CW-1:0] ad_ix = 6 * r_iss + j_iss;
    wire [CW-1:0] bd_ix = 2 * r_iss + (j_iss - 6);
    wire [CW-1:0] xj_ix = j_iss;
    wire [CW-1:0] dj_ix = j_iss - 6;
    wire signed [WP-1:0] op_a = isb ? BD[bd_ix*WP +: WP] : AD[ad_ix*WP +: WP];
    wire signed [WP-1:0] op_b = isb ? du_r[dj_ix*WP +: WP] : x_r[xj_ix*WP +: WP];
    wire signed [2*WP-1:0] prod;
    fxp_mul #(.WA(WP), .WB(WP), .LAT(MUL_LAT)) u_mul (.clk(clk), .a(op_a), .b(op_b), .p(prod));

    // ---------------------------------------------------------------- accumulator
    wire [CW-1:0] q       = cnt - MUL_LAT;                    // product at the multiplier output
    wire          acc_en  = busy && (cnt >= MUL_LAT) && (q < 48);
    wire [2:0]    j_acc   = q[2:0];
    wire signed [AW-1:0] pext = prod;                         // sign extension
    wire signed [AW-1:0] term = (j_acc >= 6) ? (pext <<< SHB) : pext;
    reg  signed [AW-1:0] acc;
    always @(posedge clk) begin
        if (acc_en) begin
            if (j_acc == 0) acc <= term;
            else            acc <= acc + term;
        end
    end

    // ---------------------------------------------------------------- round / saturate
    wire signed [WP-1:0] rs_out;
    wire                 rs_sat;
    fxp_round_sat #(.IN_W(AW), .SHIFT(FA), .OUT_W(WP), .ROUND(ROUND)) u_rs (
        .din(acc), .dout(rs_out), .sat(rs_sat));

    wire in_acc_phase = busy && (cnt >= MUL_LAT);
    wire row_done     = in_acc_phase && (q >= 8) && (q[2:0] == 0) && (q < 48);   // rows 0..4
    wire last_done    = in_acc_phase && (q == 48);                               // row 5
    wire [2:0] row_fin = q[5:3] - 1'b1;

    // ---------------------------------------------------------------- control
    always @(posedge clk) begin
        if (rst) begin
            busy    <= 1'b0;
            done    <= 1'b0;
            sat     <= 1'b0;
            x_r     <= {6*WP{1'b0}};
            cnt     <= {CW{1'b0}};
            sat_acc <= 1'b0;
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (load) begin
                    x_r <= x_init_flat;
                    sat <= 1'b0;
                end else if (start) begin
                    busy    <= 1'b1;
                    cnt     <= {CW{1'b0}};
                    du_r    <= {du1_c, du0_c};
                    sat     <= 1'b0;
                    sat_acc <= 1'b0;
                end
            end else begin
                cnt <= cnt + 1'b1;
                if (row_done) begin
                    xn_r[row_fin*WP +: WP] <= rs_out;
                    sat_acc <= sat_acc | rs_sat;
                end
                if (last_done) begin
                    x_r  <= {rs_out, xn_r[5*WP-1:0]};
                    sat  <= sat_acc | rs_sat;
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
    end
endmodule

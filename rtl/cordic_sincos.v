// Iterative rotation-mode CORDIC: (sin z, cos z) for z in [-pi/2, pi/2].
// Bit-exact with model.twin_nl.cordic:
//   xc = CINV, yc = 0
//   for i = 0..NC-1:  if z >= 0: xc, yc, z = xc - (yc>>>i), yc + (xc>>>i), z - ATAN[i]
//                     else:      xc, yc, z = xc + (yc>>>i), yc - (xc>>>i), z + ATAN[i]
//   sin = yc, cos = xc
// (>>> is the arithmetic shift, i.e. floor, as Python's >>.)
//
// Formats (signed two's complement, WC-bit words, frac FC = `LQR_NL_FC = WC-2 in the
// generated header): z, ATAN[i] = atan(2^-i), CINV = prod 1/sqrt(1+2^-2i), sin, cos.
// ATAN is NC x WC bits flattened, element i at [i*WC +: WC] (`LQR_NL_ATAN).
//
// Widths: every register is WC bits and never wraps for |z| <= pi/2 (frac FC <= WC-2):
// |xc|, |yc| stay within the rotated unit vector, ~2^FC plus a few LSB of rounding growth
// (measured max 1073741830 at WC=32), and |z| <= |z_in| < 2^(FC+1) <= 2^(WC-1). Inputs
// outside [-pi/2, pi/2] are outside the contract (the plant folds the angle first).
//
// Ports:
//   start   while idle: loads xc = CINV, yc = 0, z (the load edge); ignored while busy.
//   busy    high from the load edge until the done edge.
//   done    1-cycle pulse on the edge that registers sin, cos.
//   sin,cos result of the last rotation; held until the next done (0 after reset).
// rst is synchronous, active high, aborts a rotation in progress (busy, done, sin, cos -> 0).
//
// Timing: one iteration per cycle. Edge 0 accepts start (load), edges 1..NC run iterations
// 0..NC-1; the last one also registers sin/cos and done. LATENCY = NC (start edge -> done
// edge, NC+1 edges including the load). Verilog-2001.
`include "lqr_params.vh"
module cordic_sincos #(
    parameter WC = `LQR_WP,
    parameter NC = `LQR_NL_NC,
    parameter [NC*WC-1:0] ATAN = `LQR_NL_ATAN,
    parameter [WC-1:0]    CINV = `LQR_NL_CINV
) (
    input                      clk,
    input                      rst,
    input                      start,
    input  signed [WC-1:0]     z,
    output reg                 busy,
    output reg                 done,
    output reg signed [WC-1:0] sin,
    output reg signed [WC-1:0] cos
);
    localparam LATENCY = NC;
    localparam CW      = 8;                     // iteration counter width: NC must be < 256

    // synthesis translate_off
    initial begin
        if (NC < 1 || NC >= (1 << CW))
            $display("cordic_sincos: ERROR NC=%0d out of range 1..%0d", NC, (1 << CW) - 1);
        // header defaults are only valid together: ATAN/CINV are `LQR_NL_FC = WP-2 fractions
        if (WC == `LQR_WP && `LQR_NL_FC != WC - 2)
            $display("cordic_sincos: ERROR FC=%0d must be WC-2=%0d for the header constants",
                     `LQR_NL_FC, WC - 2);
    end
    // synthesis translate_on

    reg signed [WC-1:0] xc, yc, zc;
    reg        [CW-1:0] it;

    wire signed [WC-1:0] xs   = xc >>> it;
    wire signed [WC-1:0] ys   = yc >>> it;
    // table index clamped so the idle state (it == NC) never reads past the table
    wire        [CW-1:0] ati  = (it < NC) ? it : {CW{1'b0}};
    wire signed [WC-1:0] at   = ATAN[ati*WC +: WC];
    wire                 zpos = ~zc[WC-1];                      // z >= 0
    wire signed [WC-1:0] x_n  = zpos ? xc - ys : xc + ys;
    wire signed [WC-1:0] y_n  = zpos ? yc + xs : yc - xs;
    wire signed [WC-1:0] z_n  = zpos ? zc - at : zc + at;

    always @(posedge clk) begin
        if (rst) begin
            busy <= 1'b0;
            done <= 1'b0;
            sin  <= {WC{1'b0}};
            cos  <= {WC{1'b0}};
            it   <= {CW{1'b0}};
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) begin
                    busy <= 1'b1;
                    xc   <= CINV;
                    yc   <= {WC{1'b0}};
                    zc   <= z;
                    it   <= {CW{1'b0}};
                end
            end else begin
                xc <= x_n;
                yc <= y_n;
                zc <= z_n;
                it <= it + 1'b1;
                if (it == NC - 1) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    sin  <= y_n;
                    cos  <= x_n;
                end
            end
        end
    end
endmodule

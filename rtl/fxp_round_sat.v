// Combinational fixed-point round + arithmetic right shift + saturate.
//   ROUND=1: add 2^(SHIFT-1) then >>> SHIFT (half toward +inf); ROUND=0: >>> SHIFT (floor).
//   sat = 1 when dout was clamped to the OUT_W range. SHIFT=0 is the identity (no rounding add).
// Bit-exact with model.fixed.round_shift + saturate. Verilog-2001.
module fxp_round_sat #(
    parameter IN_W  = 39,
    parameter SHIFT = 14,
    parameter OUT_W = 18,
    parameter ROUND = 1
) (
    input  signed [IN_W-1:0]  din,
    output signed [OUT_W-1:0] dout,
    output                    sat
);
    localparam EXT  = IN_W + 1;                       // one extra bit: headroom for the rounding add
    localparam SM1  = (SHIFT > 0) ? SHIFT - 1 : 0;
    localparam [EXT-1:0] ONE  = 1;
    localparam [EXT-1:0] HALF = (ROUND != 0 && SHIFT > 0) ? (ONE << SM1) : {EXT{1'b0}};

    wire signed [EXT-1:0] ext     = din;              // sign extension
    wire signed [EXT-1:0] rounded = ext + $signed(HALF);
    wire signed [EXT-1:0] shifted = rounded >>> SHIFT;

    generate
        if (OUT_W >= EXT) begin : g_wide
            assign dout = shifted;                    // always fits
            assign sat  = 1'b0;
        end else begin : g_narrow
            // shifted fits in OUT_W bits iff bits [EXT-1:OUT_W-1] are all equal
            wire [EXT-OUT_W:0] top = shifted[EXT-1:OUT_W-1];
            assign sat = ~((&top) | ~(|top));
            wire signed [OUT_W-1:0] maxv = {1'b0, {(OUT_W-1){1'b1}}};
            wire signed [OUT_W-1:0] minv = {1'b1, {(OUT_W-1){1'b0}}};
            assign dout = sat ? (shifted[EXT-1] ? minv : maxv) : shifted[OUT_W-1:0];
        end
    endgenerate
endmodule

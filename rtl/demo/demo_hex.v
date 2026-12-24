// Signed fixed-point value on the six 7-segment digits, in decimal: "-12.345".
//   HEX5 sign, HEX4..HEX3 integer part (leading zero blank), HEX2..HEX0 thousandths.
// din is Q(WP).FP (|value| < 16 at the default formats, always < 100). It is sampled when
// `sample` pulses; the value shown is round(|din| * 1000 / 2^FP), sign shown only if nonzero.
// Outputs are active low, bit 7 = decimal point (DE10-Lite). Verilog-2001.
`include "lqr_params.vh"
module demo_hex #(
    parameter WP = `LQR_WP,
    parameter FP = `LQR_FP
) (
    input                 clk,
    input                 rst,
    input                 sample,
    input      [WP-1:0]   din,
    output reg [47:0]     hex           // {HEX5, ..., HEX0}
);
    localparam MW = WP + 10;            // |din| * 1000 < 2^(WP+10)
    localparam BW = 17;                 // binary value to convert: < 100000

    reg [2:0]    st;
    reg          neg;
    reg [WP-1:0] mag;
    reg [MW-1:0] prod;
    reg [BW-1:0] bin;
    reg [19:0]   bcd;
    reg [4:0]    n;

    wire [MW-1:0] m = {10'd0, mag};
    wire [MW-1:0] rounded = (prod + ({{(MW-1){1'b0}}, 1'b1} << (FP - 1))) >> FP;

    function [3:0] add3;
        input [3:0] d;
        begin
            add3 = (d >= 4'd5) ? d + 4'd3 : d;
        end
    endfunction
    wire [19:0] adj = {add3(bcd[19:16]), add3(bcd[15:12]), add3(bcd[11:8]), add3(bcd[7:4]), add3(bcd[3:0])};

    wire [6:0] s0, s1, s2, s3, s4;
    hex7seg h0 (.nib(bcd[3:0]),   .seg(s0));
    hex7seg h1 (.nib(bcd[7:4]),   .seg(s1));
    hex7seg h2 (.nib(bcd[11:8]),  .seg(s2));
    hex7seg h3 (.nib(bcd[15:12]), .seg(s3));
    hex7seg h4 (.nib(bcd[19:16]), .seg(s4));

    always @(posedge clk) begin
        if (rst) begin
            st  <= 3'd0;
            hex <= {48{1'b1}};          // all segments off
        end else case (st)
            3'd0: if (sample) begin
                neg <= din[WP-1];
                mag <= din[WP-1] ? (~din + 1'b1) : din;
                st  <= 3'd1;
            end
            3'd1: begin                  // * 1000 = 1024 - 16 - 8
                prod <= (m << 10) - (m << 4) - (m << 3);
                st   <= 3'd2;
            end
            3'd2: begin
                bin <= rounded[BW-1:0];
                bcd <= 20'd0;
                n   <= BW;
                st  <= 3'd3;
            end
            3'd3: begin                  // double dabble, one bit per clock
                {bcd, bin} <= {adj, bin} << 1;
                n <= n - 5'd1;
                if (n == 5'd1) st <= 3'd4;
            end
            default: begin
                hex <= {1'b1, (neg && bcd != 20'd0) ? 7'b0111111 : 7'b1111111,
                        1'b1, (bcd[19:16] == 4'd0) ? 7'b1111111 : s4,
                        1'b0, s3, 1'b1, s2, 1'b1, s1, 1'b1, s0};
                st <= 3'd0;
            end
        endcase
    end
endmodule

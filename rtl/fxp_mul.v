// Signed multiplier, full-precision product. LAT = total latency in clock cycles:
//   LAT = 0   combinational (clk unused);
//   LAT = 1   one output register;
//   LAT >= 2  one input register on a and b, then LAT-1 output registers. With LAT = 2 this
//             is the input + output register pair that the synthesis tool can place into the
//             embedded multiplier's own registers.
// The product of the operands presented at edge i appears on p after edge i+LAT-1 (one new
// pair per clock), for every LAT. Verilog-2001.
module fxp_mul #(
    parameter WA  = 18,
    parameter WB  = 18,
    parameter LAT = 0
) (
    input                          clk,
    input  signed [WA-1:0]         a,
    input  signed [WB-1:0]         b,
    output signed [WA+WB-1:0]      p
);
    generate
        if (LAT == 0) begin : g_comb
            assign p = a * b;
        end else if (LAT == 1) begin : g_out
            reg signed [WA+WB-1:0] p_r;
            always @(posedge clk)
                p_r <= a * b;
            assign p = p_r;
        end else begin : g_inout
            reg signed [WA-1:0]    a_r;
            reg signed [WB-1:0]    b_r;
            reg signed [WA+WB-1:0] pipe [0:LAT-2];
            integer i;
            always @(posedge clk) begin
                a_r     <= a;
                b_r     <= b;
                pipe[0] <= a_r * b_r;
                for (i = 1; i < LAT - 1; i = i + 1)
                    pipe[i] <= pipe[i-1];
            end
            assign p = pipe[LAT-2];
        end
    endgenerate
endmodule

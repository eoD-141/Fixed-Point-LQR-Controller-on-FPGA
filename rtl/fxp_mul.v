// Signed multiplier, full-precision product. LAT = number of output register stages
// (0 = combinational; clk unused). Verilog-2001.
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
    wire signed [WA+WB-1:0] prod = a * b;

    generate
        if (LAT == 0) begin : g_comb
            assign p = prod;
        end else begin : g_pipe
            reg signed [WA+WB-1:0] pipe [0:LAT-1];
            integer i;
            always @(posedge clk) begin
                pipe[0] <= prod;
                for (i = 1; i < LAT; i = i + 1)
                    pipe[i] <= pipe[i-1];
            end
            assign p = pipe[LAT-1];
        end
    endgenerate
endmodule

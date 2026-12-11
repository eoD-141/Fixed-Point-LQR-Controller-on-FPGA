// Tick generator: while en is high, tick is a 1-cycle pulse every DIV clock cycles
// (DIV = 50_000 gives Ts = 1 ms at 50 MHz). The first tick is high after the DIV-th rising
// edge with en high. en low (or rst, synchronous, active high) clears the divider, so a
// RUN -> stop -> RUN sequence always waits a full period. DIV >= 1. Verilog-2001.
module tick_gen #(
    parameter DIV = 50000
) (
    input      clk,
    input      rst,
    input      en,
    output reg tick
);
    // counter width: enough bits for DIV-1 (constant function, Verilog-2001)
    function integer clog2;
        input integer v;
        integer t;
        begin
            clog2 = 0;
            for (t = v - 1; t > 0; t = t >> 1)
                clog2 = clog2 + 1;
        end
    endfunction
    localparam CW = (DIV > 1) ? clog2(DIV) : 1;

    // synthesis translate_off
    initial if (DIV < 1) $display("tick_gen: ERROR DIV=%0d must be >= 1", DIV);
    // synthesis translate_on

    reg [CW-1:0] cnt;
    always @(posedge clk) begin
        if (rst || !en) begin
            cnt  <= {CW{1'b0}};
            tick <= 1'b0;
        end else if (cnt == DIV - 1) begin
            cnt  <= {CW{1'b0}};
            tick <= 1'b1;
        end else begin
            cnt  <= cnt + 1'b1;
            tick <= 1'b0;
        end
    end
endmodule

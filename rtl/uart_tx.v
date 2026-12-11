// UART transmitter, 8N1, LSB first. A one-cycle `start` pulse while !busy sends `data`.
// busy is high from the edge after start until the stop bit has finished. Verilog-2001.
module uart_tx #(
    parameter CLKS_PER_BIT = 434
) (
    input            clk,
    input            rst,
    input      [7:0] data,
    input            start,
    output reg       tx,
    output           busy
);
    localparam CW = 16;
    localparam [CW-1:0] FULL = CLKS_PER_BIT - 1;

    reg          active;
    reg [CW-1:0] cnt;
    reg [3:0]    n;        // bits left including the one being sent (start+8+stop = 10)
    reg [8:0]    sh;       // remaining data bits then stop (1)

    assign busy = active;

    always @(posedge clk) begin
        if (rst) begin
            active <= 1'b0;
            tx     <= 1'b1;
            cnt    <= {CW{1'b0}};
            n      <= 4'd0;
            sh     <= 9'h1FF;
        end else if (!active) begin
            if (start) begin
                active <= 1'b1;
                tx     <= 1'b0;                 // start bit
                cnt    <= FULL;
                n      <= 4'd10;
                sh     <= {1'b1, data};
            end
        end else begin
            if (cnt == 0) begin
                cnt <= FULL;
                n   <= n - 4'd1;
                if (n == 4'd1) begin
                    active <= 1'b0;
                    tx     <= 1'b1;
                end else begin
                    tx <= sh[0];
                    sh <= {1'b1, sh[8:1]};
                end
            end else cnt <= cnt - 1'b1;
        end
    end
endmodule

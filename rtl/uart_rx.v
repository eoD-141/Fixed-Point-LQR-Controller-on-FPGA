// UART receiver, 8N1, LSB first. `rx` must already be synchronous to clk (2-FF in the top).
// valid pulses for one cycle with the received byte in data. The start bit is re-checked at
// its centre (a glitch is dropped); the stop bit is not checked. Verilog-2001.
module uart_rx #(
    parameter CLKS_PER_BIT = 434
) (
    input            clk,
    input            rst,
    input            rx,
    output reg [7:0] data,
    output reg       valid
);
    localparam CW = 16;
    localparam [CW-1:0] FULL = CLKS_PER_BIT - 1;
    localparam [CW-1:0] HALF = CLKS_PER_BIT / 2 - 1;     // start edge -> start-bit centre

    localparam [1:0] S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;
    reg [1:0]    state;
    reg [CW-1:0] cnt;
    reg [2:0]    bit_i;
    reg [7:0]    sh;

    always @(posedge clk) begin
        valid <= 1'b0;
        if (rst) begin
            state <= S_IDLE;
            cnt   <= {CW{1'b0}};
            bit_i <= 3'd0;
            sh    <= 8'd0;
            data  <= 8'd0;
        end else begin
            case (state)
                S_IDLE: if (!rx) begin
                    state <= S_START;
                    cnt   <= HALF;
                end
                S_START: begin
                    if (cnt == 0) begin
                        if (rx) state <= S_IDLE;            // glitch, not a start bit
                        else begin
                            state <= S_DATA;
                            cnt   <= FULL;
                            bit_i <= 3'd0;
                        end
                    end else cnt <= cnt - 1'b1;
                end
                S_DATA: begin
                    if (cnt == 0) begin
                        sh    <= {rx, sh[7:1]};
                        cnt   <= FULL;
                        bit_i <= bit_i + 3'd1;
                        if (bit_i == 3'd7) state <= S_STOP;
                    end else cnt <= cnt - 1'b1;
                end
                default: begin                              // S_STOP: wait for its centre
                    if (cnt == 0) begin
                        data  <= sh;
                        valid <= 1'b1;
                        state <= S_IDLE;
                    end else cnt <= cnt - 1'b1;
                end
            endcase
        end
    end
endmodule

// UART host bridge: 8N1 serial <-> lqr_system register bus (docs/register_map.md).
//   write: 'W'(0x57), addr, d3, d2, d1, d0 (big-endian)  ->  reply 0x06
//   read : 'R'(0x52), addr                               ->  reply d3, d2, d1, d0
// Any other byte received while waiting for a command is ignored. Bytes received while a
// reply is being sent are dropped (the host waits for the reply). No timeout (a half-sent
// command waits for its remaining bytes).
// Bus timing: we / re are one-cycle pulses with addr (and wdata) held; the regfile registers
// rdata on the edge that samples re, so rdata is captured the cycle after re. Verilog-2001.
module uart_bridge #(
    parameter CLKS_PER_BIT = 434
) (
    input             clk,
    input             rst,
    input             rx,
    output            tx,
    output reg [7:0]  addr,
    output reg [31:0] wdata,
    output            we,
    output            re,
    input      [31:0] rdata
);
    wire [7:0] rx_data;
    wire       rx_valid;
    reg  [7:0] tx_data;
    reg        tx_start;
    wire       tx_busy;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk), .rst(rst), .rx(rx), .data(rx_data), .valid(rx_valid));
    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst(rst), .data(tx_data), .start(tx_start), .tx(tx), .busy(tx_busy));

    localparam [3:0] S_CMD = 4'd0, S_WADDR = 4'd1, S_WDATA = 4'd2, S_WRITE = 4'd3,
                     S_RADDR = 4'd4, S_READ = 4'd5, S_CAPT = 4'd6, S_SEND = 4'd7;
    reg [3:0]  state;
    reg [1:0]  nbyte;       // write data bytes received (0..3)
    reg [2:0]  left;        // reply bytes still to start
    reg [31:0] sh;          // reply bytes, next one in [31:24]

    assign we = (state == S_WRITE);
    assign re = (state == S_READ);

    always @(posedge clk) begin
        tx_start <= 1'b0;
        if (rst) begin
            state <= S_CMD;
            nbyte <= 2'd0;
            left  <= 3'd0;
            sh    <= 32'd0;
            addr  <= 8'd0;
            wdata <= 32'd0;
            tx_data <= 8'd0;
        end else begin
            case (state)
                S_CMD: if (rx_valid) begin
                    if (rx_data == 8'h57)      state <= S_WADDR;
                    else if (rx_data == 8'h52) state <= S_RADDR;
                end
                S_WADDR: if (rx_valid) begin
                    addr  <= rx_data;
                    nbyte <= 2'd0;
                    state <= S_WDATA;
                end
                S_WDATA: if (rx_valid) begin
                    wdata <= {wdata[23:0], rx_data};
                    nbyte <= nbyte + 2'd1;
                    if (nbyte == 2'd3) state <= S_WRITE;
                end
                S_WRITE: begin                       // we = 1 this cycle
                    sh    <= {8'h06, 24'd0};
                    left  <= 3'd1;
                    state <= S_SEND;
                end
                S_RADDR: if (rx_valid) begin
                    addr  <= rx_data;
                    state <= S_READ;
                end
                S_READ: state <= S_CAPT;             // re = 1 this cycle
                S_CAPT: begin                        // rdata valid now
                    sh    <= rdata;
                    left  <= 3'd4;
                    state <= S_SEND;
                end
                default: begin                       // S_SEND
                    if (left == 3'd0) begin
                        if (!tx_busy && !tx_start) state <= S_CMD;
                    end else if (!tx_busy && !tx_start) begin
                        tx_data  <= sh[31:24];
                        tx_start <= 1'b1;
                        sh       <= {sh[23:0], 8'd0};
                        left     <= left - 3'd1;
                    end
                end
            endcase
        end
    end
endmodule

// DE10-Lite (10M50DAF484C7G) board top: lqr_system + UART host bridge + display.
//   MAX10_CLK1_50   50 MHz clock
//   KEY[0]          reset (active low), synchronised; KEY[1] unused
//   SW[2:0]         plant state index shown on HEX (0..5 = px,pz,theta,vx,vz,omega; 6,7 -> 0)
//   HEX5..HEX0      top 24 bits of the selected 32-bit plant state, hex, HEX5 most significant
//                   (decimal points off; bit 7, active low)
//   LEDR[3:0]       STATUS[3:0], LEDR[4] STATUS.OVERRUN, LEDR[9] toggles on every tick_done
//   GPIO[0]         UART RX (input), GPIO[1] UART TX; all other GPIO high-Z
// UART: 8N1 115200 baud at the default CLKS_PER_BIT = 434 (override for simulation).
// All asynchronous inputs (KEY[0], SW, UART RX) go through 2-FF synchronisers. Verilog-2001.
`include "lqr_params.vh"
module de10lite_top #(
    parameter CLKS_PER_BIT = 434,
    parameter DIV          = 50000,
    parameter N_MAC        = 2,     // MAC units in lqr_core (1,2,3,6,12)
    parameter MUL_LAT      = 0,     // multiplier latency (timing fallback: 2 = in+out regs)
    parameter PLANT        = 0      // 0: plant_linear, 1: plant_nonlinear (build-time)
) (
    input         MAX10_CLK1_50,
    input  [1:0]  KEY,
    input  [9:0]  SW,
    output [9:0]  LEDR,
    output [7:0]  HEX0,
    output [7:0]  HEX1,
    output [7:0]  HEX2,
    output [7:0]  HEX3,
    output [7:0]  HEX4,
    output [7:0]  HEX5,
    inout  [35:0] GPIO
);
    localparam WP = `LQR_WP;
    wire clk = MAX10_CLK1_50;

    // synthesis translate_off
    initial if (WP != 32) $display("de10lite_top: ERROR display assumes WP = 32");
    // synthesis translate_on

    // ---------------------------------------------------------------- synchronisers
    // initial values: the design powers up in reset until KEY[0] has been seen high twice
    reg [1:0] key_s = 2'b00;
    reg [1:0] rx_s  = 2'b11;
    reg [2:0] sw_s0 = 3'b000, sw_s1 = 3'b000;
    always @(posedge clk) begin
        key_s <= {key_s[0], KEY[0]};
        rx_s  <= {rx_s[0], GPIO[0]};
        sw_s0 <= SW[2:0];
        sw_s1 <= sw_s0;
    end
    wire rst = ~key_s[1];
    wire rx  = rx_s[1];

    // ---------------------------------------------------------------- core + bridge
    wire [7:0]       addr;
    wire [31:0]      wdata, rdata;
    wire             we, re, tick_done, tx;
    wire [4:0]       status;
    wire [6*WP-1:0]  x_flat;

    uart_bridge #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_bridge (
        .clk(clk), .rst(rst), .rx(rx), .tx(tx),
        .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata));

    lqr_system #(.DIV(DIV), .N_MAC(N_MAC), .MUL_LAT(MUL_LAT),
                .PLANT(PLANT)) u_sys (
        .clk(clk), .rst(rst), .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata),
        .tick_done(tick_done), .status_o(status), .x_flat_o(x_flat));

    // ---------------------------------------------------------------- pins
    assign GPIO = {{34{1'bz}}, tx, 1'bz};

    // ---------------------------------------------------------------- LEDs
    reg heartbeat = 1'b0;
    always @(posedge clk) begin
        if (rst)            heartbeat <= 1'b0;
        else if (tick_done) heartbeat <= ~heartbeat;
    end
    assign LEDR = {heartbeat, 4'b0000, status[4:0]};

    // ---------------------------------------------------------------- display
    reg [31:0] xsel;
    always @* begin
        case (sw_s1)
            3'd0:    xsel = x_flat[0*WP +: WP];
            3'd1:    xsel = x_flat[1*WP +: WP];
            3'd2:    xsel = x_flat[2*WP +: WP];
            3'd3:    xsel = x_flat[3*WP +: WP];
            3'd4:    xsel = x_flat[4*WP +: WP];
            3'd5:    xsel = x_flat[5*WP +: WP];
            default: xsel = 32'd0;
        endcase
    end
    wire [23:0] shown = xsel[31:8];     // WP = 32: top 24 bits

    wire [6:0] seg0, seg1, seg2, seg3, seg4, seg5;
    hex7seg u_h0 (.nib(shown[3:0]),   .seg(seg0));
    hex7seg u_h1 (.nib(shown[7:4]),   .seg(seg1));
    hex7seg u_h2 (.nib(shown[11:8]),  .seg(seg2));
    hex7seg u_h3 (.nib(shown[15:12]), .seg(seg3));
    hex7seg u_h4 (.nib(shown[19:16]), .seg(seg4));
    hex7seg u_h5 (.nib(shown[23:20]), .seg(seg5));
    assign HEX0 = {1'b1, seg0};
    assign HEX1 = {1'b1, seg1};
    assign HEX2 = {1'b1, seg2};
    assign HEX3 = {1'b1, seg3};
    assign HEX4 = {1'b1, seg4};
    assign HEX5 = {1'b1, seg5};
endmodule

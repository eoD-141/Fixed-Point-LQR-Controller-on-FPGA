// Simulation wrapper for de10lite_top: gives cocotb a plain driver for the UART RX pin
// (GPIO[0]) and a plain monitor of the TX pin (GPIO[1]); the board top itself is unchanged.
`timescale 1ns/1ps
module tb_top #(
    parameter CLKS_PER_BIT = 434,
    parameter DIV          = 50000
) (
    input         MAX10_CLK1_50,
    input  [1:0]  KEY,
    input  [9:0]  SW,
    output [9:0]  LEDR,
    output [7:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    input         rx_drv,
    output        tx_mon
);
    wire [35:0] GPIO;
    assign GPIO[0] = rx_drv;
    assign tx_mon  = GPIO[1];
    de10lite_top #(.CLKS_PER_BIT(CLKS_PER_BIT), .DIV(DIV)) dut (
        .MAX10_CLK1_50(MAX10_CLK1_50), .KEY(KEY), .SW(SW), .LEDR(LEDR),
        .HEX0(HEX0), .HEX1(HEX1), .HEX2(HEX2), .HEX3(HEX3), .HEX4(HEX4), .HEX5(HEX5),
        .GPIO(GPIO));
endmodule

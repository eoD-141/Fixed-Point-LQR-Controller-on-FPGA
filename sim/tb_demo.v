// Simulation wrapper for de10lite_demo_top: plain UART pins and per-tick taps of what the
// plant and controller really used, so a test can replay the flight on the Python twin.
`timescale 1ns/1ps
`include "lqr_params.vh"
module tb_demo #(
    parameter CLKS_PER_BIT = 8,
    parameter DIV          = 200,
    parameter SLOW_DIV     = 2000,
    parameter DEB          = 20,
    parameter KICK_TICKS   = 20,
    parameter HEX_DIV      = 100,
    parameter BLINK_TICKS  = 5
) (
    input         MAX10_CLK1_50,
    input  [1:0]  KEY,
    input  [9:0]  SW,
    output [9:0]  LEDR,
    output [7:0]  HEX0, HEX1, HEX2, HEX3, HEX4, HEX5,
    output [3:0]  VGA_R, VGA_G, VGA_B,
    output        VGA_HS, VGA_VS,
    input         rx_drv,
    output        tx_mon,
    output                   tick_done,
    output [6*`LQR_WP-1:0]   x_flat,
    output [2*`LQR_W-1:0]    u_core, u_shown, d_used,
    output [6*`LQR_W-1:0]    xref_used,
    output [12*`LQR_W-1:0]   k_used
);
    wire [35:0] GPIO;
    assign GPIO[0] = rx_drv;
    assign tx_mon  = GPIO[1];
    de10lite_demo_top #(.CLKS_PER_BIT(CLKS_PER_BIT), .DIV(DIV), .SLOW_DIV(SLOW_DIV), .DEB(DEB),
                        .KICK_TICKS(KICK_TICKS), .HEX_DIV(HEX_DIV), .BLINK_TICKS(BLINK_TICKS)) dut (
        .MAX10_CLK1_50(MAX10_CLK1_50), .KEY(KEY), .SW(SW), .LEDR(LEDR),
        .HEX0(HEX0), .HEX1(HEX1), .HEX2(HEX2), .HEX3(HEX3), .HEX4(HEX4), .HEX5(HEX5),
        .VGA_R(VGA_R), .VGA_G(VGA_G), .VGA_B(VGA_B), .VGA_HS(VGA_HS), .VGA_VS(VGA_VS),
        .GPIO(GPIO));
    assign tick_done = dut.tick_done;
    assign x_flat    = dut.x_flat;
    assign u_core    = dut.u_sys.u_flat;
    assign u_shown   = dut.u_flat;
    assign d_used    = dut.u_sys.d_flat;
    assign xref_used = dut.u_sys.xref_flat;
    assign k_used    = dut.u_sys.k_flat;
endmodule

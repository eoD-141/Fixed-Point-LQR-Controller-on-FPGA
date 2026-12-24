// DE10-Lite stand-alone demo: lqr_system (controller + simulated drone) with VGA picture,
// switch/key control and the UART register bridge. Flies on its own after power-up; needs no
// PC and no sensors. Guide: docs/bring_up.md. The core is the same RTL as in de10lite_top.
//   MAX10_CLK1_50   50 MHz clock (the only clock)
//   KEY[0]          restart (reset, active low)      KEY[1]   kick the drone
//   SW[2:0]         value on HEX: 0 px, 1 pz (m), 2 theta (rad), 3 vx, 4 vz (m/s),
//                   5 omega (rad/s), 6 F1, 7 F2 (N); decimal, three places
//   SW[4:3]         target px: 01 +0.75 m, 10 -0.75 m, else 0
//   SW[6:5]         target pz: 01 +0.50 m, 10 -0.50 m, else 0
//                   (the controller's reference moves there at 1.5 m/s per axis)
//   SW[7]           kick type: 0 roll, 1 gust down
//   SW[8]           slow motion (10x slower)         SW[9]    controller off (K = 0)
//   LEDR[4:0]       sticky STATUS flags (docs/register_map.md); cleared by a kick or a new target
//   LEDR[5] kick in progress, [6] slow motion, [7] controller off,
//   LEDR[8] on target (px and pz within 2 cm), [9] blinks at 1 Hz while ticks run in real time
//   VGA             640x480 picture (rtl/demo/demo_vga.v)
//   GPIO[0]         UART RX (input), GPIO[1] UART TX, 115200 8N1; all other GPIO high-Z
// All asynchronous inputs go through 2-FF synchronisers. Verilog-2001.
`include "lqr_params.vh"
module de10lite_demo_top #(
    parameter CLKS_PER_BIT = 434,
    parameter DIV          = 50000,     // 1 ms tick
    parameter SLOW_DIV     = 500000,    // slow motion: one tick per 10 ms
    parameter DEB          = 500000,    // debounce: 10 ms
    parameter KICK_TICKS   = 20,
    parameter HEX_DIV      = 5000000,   // display refresh: 10 per second
    parameter BLINK_TICKS  = 500,
    parameter N_MAC        = 2,
    parameter MUL_LAT      = 2,         // extra timing margin; results are identical for any value
    parameter PLANT        = 1          // nonlinear drone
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
    output [3:0]  VGA_R,
    output [3:0]  VGA_G,
    output [3:0]  VGA_B,
    output        VGA_HS,
    output        VGA_VS,
    inout  [35:0] GPIO
);
    localparam W = `LQR_W, FS = `LQR_FS, FU = `LQR_FU, WP = `LQR_WP, FP = `LQR_FP;
    wire clk = MAX10_CLK1_50;

    // powers up in reset until KEY[0] has been seen high twice
    reg [1:0] key_s = 2'b00, rx_s = 2'b11;
    always @(posedge clk) begin
        key_s <= {key_s[0], KEY[0]};
        rx_s  <= {rx_s[0], GPIO[0]};
    end
    wire rst = ~key_s[1];

    // ---------------------------------------------------------------- bus: UART wins
    wire [7:0]      h_addr, d_addr;
    wire [31:0]     h_wdata, d_wdata, rdata;
    wire            h_we, h_re, d_req, d_wr, tick_done, tx;
    wire            h_act = h_we | h_re;
    wire            d_gnt = d_req & ~h_act;
    wire [4:0]      status;
    wire [6*WP-1:0] x_flat;

    uart_bridge #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_bridge (
        .clk(clk), .rst(rst), .rx(rx_s[1]), .tx(tx),
        .addr(h_addr), .wdata(h_wdata), .we(h_we), .re(h_re), .rdata(rdata));

    lqr_system #(.DIV(DIV), .N_MAC(N_MAC), .MUL_LAT(MUL_LAT), .PLANT(PLANT)) u_sys (
        .clk(clk), .rst(rst),
        .addr(h_act ? h_addr : d_addr), .wdata(h_act ? h_wdata : d_wdata),
        .we(h_we | (d_gnt & d_wr)), .re(h_re | (d_gnt & ~d_wr)), .rdata(rdata),
        .tick_done(tick_done), .status_o(status), .x_flat_o(x_flat));

    assign GPIO = {{34{1'bz}}, tx, 1'bz};

    // ---------------------------------------------------------------- switches and keys
    wire signed [W-1:0] tgt_px, tgt_pz;
    wire [2*W-1:0]      u_flat;
    wire                kick_on, slow, ctl_off, target_new;

    demo_ctrl #(.DEB(DEB), .SLOW_DIV(SLOW_DIV), .KICK_TICKS(KICK_TICKS)) u_ctrl (
        .clk(clk), .rst(rst), .sw(SW[9:3]), .key(~KEY[1]), .tick_done(tick_done),
        .req(d_req), .gnt(d_gnt), .wr(d_wr), .addr(d_addr), .wdata(d_wdata), .rdata(rdata),
        .tgt_px(tgt_px), .tgt_pz(tgt_pz), .u_flat(u_flat),
        .kick_on(kick_on), .slow(slow), .ctl_off(ctl_off), .target_new(target_new));

    // ---------------------------------------------------------------- picture
    reg tick_q;                                 // position is stable one clock after tick_done
    always @(posedge clk) tick_q <= tick_done;

    demo_vga u_vga (
        .clk(clk), .rst(rst), .x_flat(x_flat), .u_flat(u_flat),
        .xref_px(tgt_px), .xref_pz(tgt_pz), .plot(tick_q), .clear(target_new),
        .kick_on(kick_on), .ctl_off(ctl_off), .frame(),
        .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B));

    // ---------------------------------------------------------------- 7-segment value
    reg [2:0]  sel0 = 3'd0, sel = 3'd0;
    reg [31:0] hex_cnt;
    reg        hex_go;
    reg [WP-1:0] shown;
    wire [47:0]  hex;
    always @(posedge clk) begin
        sel0 <= SW[2:0];
        sel  <= sel0;
        case (sel)
            3'd6:    shown <= {{WP{u_flat[W-1]}},   u_flat[0 +: W]} << (FP - FU);
            3'd7:    shown <= {{WP{u_flat[2*W-1]}}, u_flat[W +: W]} << (FP - FU);
            default: shown <= x_flat[sel*WP +: WP];
        endcase
        if (rst) begin
            hex_cnt <= 32'd0;
            hex_go  <= 1'b0;
        end else begin
            hex_go  <= (hex_cnt == HEX_DIV - 1);
            hex_cnt <= (hex_cnt == HEX_DIV - 1) ? 32'd0 : hex_cnt + 32'd1;
        end
    end
    demo_hex u_hex (.clk(clk), .rst(rst), .sample(hex_go), .din(shown), .hex(hex));
    assign {HEX5, HEX4, HEX3, HEX2, HEX1, HEX0} = hex;

    // ---------------------------------------------------------------- LEDs
    localparam signed [WP:0] TOL = (1 << FP) / 50;      // 2 cm
    wire signed [WP:0] ref_x = $signed({{(WP+1){tgt_px[W-1]}}, tgt_px}) <<< (FP - FS);
    wire signed [WP:0] ref_z = $signed({{(WP+1){tgt_pz[W-1]}}, tgt_pz}) <<< (FP - FS);
    wire signed [WP-1:0] px = x_flat[0*WP +: WP], pz = x_flat[1*WP +: WP];
    reg  signed [WP:0] ex, ez;
    reg                on_target, blink;
    reg  [15:0]        blink_cnt;
    always @(posedge clk) begin
        ex <= px - ref_x;
        ez <= pz - ref_z;
        on_target <= (ex <= TOL) && (ex >= -TOL) && (ez <= TOL) && (ez >= -TOL);
        if (rst) begin
            blink     <= 1'b0;
            blink_cnt <= 16'd0;
        end else if (tick_done) begin
            blink_cnt <= (blink_cnt == BLINK_TICKS - 1) ? 16'd0 : blink_cnt + 16'd1;
            if (blink_cnt == BLINK_TICKS - 1) blink <= ~blink;
        end
    end
    assign LEDR = {blink, on_target, ctl_off, slow, kick_on, status};
endmodule

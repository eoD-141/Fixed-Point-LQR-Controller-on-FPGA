// Testbenches behind the waveforms in docs/waveforms.md (driven by scripts/waveforms.py).
//
// Plain Verilog-2001, no cocotb. Each top module plays one short scenario and writes waves.vcd in
// the working directory; the script reads it, checks the timing against the documented cycle
// counts, and draws the figures from it.
// Clock: 50 MHz (20 ns), as on the board. Inputs change on falling edges, half a cycle before
// the rising edge that samples them.
`timescale 1ns/1ps
`include "lqr_params.vh"

// ------------------------------------------------------------------ lqr_system on its host bus
module tb_wave_sys;
    parameter PLANT   = 0;
    parameter N_MAC   = 2;
    parameter MUL_LAT = 0;
    parameter DIV     = 50000;
    parameter SCN     = 0;      // see the case statement below

    localparam W = `LQR_W, FS = `LQR_FS, FU = `LQR_FU, WP = `LQR_WP, FP = `LQR_FP;
    localparam [7:0] CTRL = 8'h00, STATUS = 8'h01, XREF = 8'h20, DIST = 8'h2A, COMMIT = 8'h2C,
                     X0 = 8'h30;
    localparam [31:0] RUN = 1, STEP = 2, SOFT_RESET = 4, LOAD_X0 = 8;

    reg         clk = 1'b0, rst = 1'b1;
    reg  [7:0]  addr = 0;
    reg  [31:0] wdata = 0;
    reg         we = 1'b0, re = 1'b0;
    wire [31:0] rdata;
    wire        tick_done;
    wire [4:0]  status;
    wire [6*WP-1:0] x;
    wire [2*W-1:0]  u = u_sys.u_flat;
    wire [31:0]     tick_count = u_sys.u_rf.tick_count;

    always #10 clk = ~clk;

    lqr_system #(.PLANT(PLANT), .N_MAC(N_MAC), .MUL_LAT(MUL_LAT), .DIV(DIV)) u_sys (
        .clk(clk), .rst(rst), .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata),
        .tick_done(tick_done), .status_o(status), .x_flat_o(x));

    task wr(input [7:0] a, input [31:0] d);
        begin
            addr = a; wdata = d; we = 1'b1;
            @(negedge clk);
            we = 1'b0;
        end
    endtask
    task rd(input [7:0] a);
        begin
            addr = a; re = 1'b1;
            @(negedge clk);
            re = 1'b0;
        end
    endtask
    task idle(input integer n);
        repeat (n) @(negedge clk);
    endtask
    task wait_done;
        begin
            @(negedge clk);
            while (!tick_done) @(negedge clk);
        end
    endtask

    integer k;
    initial begin
        $dumpfile("waves.vcd");
        if (SCN == 5)                       // long flight: only the top-level taps
            $dumpvars(1, tb_wave_sys);
        else
            $dumpvars(0, tb_wave_sys);
        idle(3);
        rst = 1'b0;
        idle(1);
        case (SCN)
            0, 1: begin                     // one tick; 1: large angle (one wrap and a fold)
                wr(X0 + 0, 32'sd1 * (1 << FP) / 10);                    // px = 0.1 m
                wr(X0 + 1, 32'sd1 * (1 << FP) / 10);                    // pz = 0.1 m
                wr(X0 + 2, SCN ? 9 * (1 << (FP - 1)) + (1 << (FP + 2))  // theta = 8.5 rad
                               : (1 << FP) / 10);                       // theta = 0.1 rad
                wr(CTRL, SOFT_RESET | LOAD_X0);
                idle(3);
                wr(CTRL, STEP);
                wait_done;
                idle(4);
            end
            2: begin                        // shadow registers and COMMIT
                wr(XREF, 1 << (FS - 1));    // px reference 0.5 m
                rd(XREF);
                idle(1);
                wr(CTRL, STEP);             // no COMMIT yet: this tick keeps the old value
                wait_done;
                idle(1);
                wr(COMMIT, 1);
                rd(CTRL);                   // bit 4: commit pending
                idle(1);
                wr(CTRL, STEP);             // copied at this tick boundary
                idle(1);
                rd(CTRL);
                wait_done;
                idle(4);
            end
            3: begin                        // disturbance: one tick only
                wr(DIST + 0,  (1 << FU) / 10);
                wr(DIST + 1, -(1 << FU) / 10);
                idle(1);
                wr(CTRL, STEP);
                wait_done;
                idle(1);
                wr(CTRL, STEP);
                wait_done;
                idle(4);
            end
            4: begin                        // RUN with DIV shorter than a tick: overrun
                wr(CTRL, RUN);
                idle(4 * DIV);
                wr(CTRL, 0);
                idle(80);
                wr(STATUS, 32'h10);
                idle(4);
            end
            5: begin                        // flight: step to (1 m, 1 m), roll kick at 3 s
                wr(XREF + 0, 1 << FS);
                wr(XREF + 1, 1 << FS);
                wr(COMMIT, 1);
                for (k = 0; k < 5000; k = k + 1) begin
                    if (k >= 3000 && k < 3020) begin
                        wr(DIST + 0,  (1 << FU) / 10);
                        wr(DIST + 1, -(1 << FU) / 10);
                    end
                    wr(STATUS, 32'h1F);     // so STATUS shows the flags of one tick
                    wr(CTRL, STEP);
                    wait_done;
                end
                idle(2);
            end
            default: begin                  // 6: RUN at the real sample period
                wr(X0 + 0, 32'sd1 * (1 << FP) / 10);
                wr(CTRL, SOFT_RESET | LOAD_X0 | RUN);
                idle(3 * DIV + 200);
            end
        endcase
        $finish;
    end
endmodule

// ------------------------------------------------------------------ rounding and saturation
module tb_wave_round;
    // Q12.4 -> 6-bit integer: small enough to check by hand
    reg                clk = 1'b0;
    reg  signed [11:0] din = 0;
    wire signed [5:0]  near, trunc;
    wire               near_sat, trunc_sat;
    always #10 clk = ~clk;
    fxp_round_sat #(.IN_W(12), .SHIFT(4), .OUT_W(6), .ROUND(1)) u_near (
        .din(din), .dout(near), .sat(near_sat));
    fxp_round_sat #(.IN_W(12), .SHIFT(4), .OUT_W(6), .ROUND(0)) u_trunc (
        .din(din), .dout(trunc), .sat(trunc_sat));
    initial begin
        $dumpfile("waves.vcd");
        $dumpvars(0, tb_wave_round);
        @(posedge clk) din <=  12'sd36;     //  2.25
        @(posedge clk) din <=  12'sd40;     //  2.5   tie
        @(posedge clk) din <=  12'sd44;     //  2.75
        @(posedge clk) din <= -12'sd36;     // -2.25
        @(posedge clk) din <= -12'sd40;     // -2.5   tie
        @(posedge clk) din <= -12'sd44;     // -2.75
        @(posedge clk) din <=  12'sd504;    // 31.5   nearest reaches 32: saturates
        @(posedge clk) din <=  12'sd800;    // 50.0
        @(posedge clk) din <= -12'sd800;    // -50.0
        @(posedge clk) din <=  12'sd0;
        @(posedge clk) $finish;
    end
endmodule

// ------------------------------------------------------------------ UART bridge, 115200 baud
module tb_wave_uart;
    localparam CPB = 434;                   // clocks per bit, as on the board
    reg         clk = 1'b0, rst = 1'b1, rx = 1'b1;
    wire        tx, we, re, tick_done;
    wire [7:0]  addr;
    wire [31:0] wdata, rdata;
    wire [4:0]  status;
    wire [6*`LQR_WP-1:0] x;
    always #10 clk = ~clk;
    uart_bridge #(.CLKS_PER_BIT(CPB)) u_bridge (
        .clk(clk), .rst(rst), .rx(rx), .tx(tx), .addr(addr), .wdata(wdata), .we(we), .re(re),
        .rdata(rdata));
    lqr_system u_sys (
        .clk(clk), .rst(rst), .addr(addr), .wdata(wdata), .we(we), .re(re), .rdata(rdata),
        .tick_done(tick_done), .status_o(status), .x_flat_o(x));
    task send(input [7:0] b);
        integer i;
        begin
            rx = 1'b0;
            repeat (CPB) @(negedge clk);
            for (i = 0; i < 8; i = i + 1) begin
                rx = b[i];
                repeat (CPB) @(negedge clk);
            end
            rx = 1'b1;
            repeat (CPB) @(negedge clk);
        end
    endtask
    initial begin
        $dumpfile("waves.vcd");
        $dumpvars(1, tb_wave_uart);
        $dumpvars(0, u_bridge);
        repeat (3) @(negedge clk);
        rst = 1'b0;
        repeat (CPB) @(negedge clk);
        send(8'h57); send(8'h20);                               // 'W', XREF[0]
        send(8'h00); send(8'h00); send(8'h10); send(8'h00);     // 0x1000 = 0.5 m
        repeat (12 * CPB) @(negedge clk);
        send(8'h52); send(8'h20);                               // 'R', XREF[0]
        repeat (42 * CPB) @(negedge clk);
        $finish;
    end
endmodule

// ------------------------------------------------------------------ VGA timing
module tb_wave_vga;
    localparam WP = `LQR_WP, FP = `LQR_FP, W = `LQR_W, FU = `LQR_FU, FS = `LQR_FS;
    reg  clk = 1'b0, rst = 1'b1;
    wire frame, hs, vs;
    wire [3:0] r, g, b;
    wire signed [WP-1:0] px = 32'sd1 << (FP - 1);           // 0.5 m
    wire signed [WP-1:0] th = 32'sd1 << (FP - 2);           // 0.25 rad
    wire [9:0] hc = u_vga.hc, vc = u_vga.vc;
    wire [2:0] setup_step = u_vga.fs;
    wire       cordic_busy = u_vga.c_busy;
    always #10 clk = ~clk;
    demo_vga u_vga (
        .clk(clk), .rst(rst), .x_flat({96'd0, th, 32'd0, px}), .u_flat(`LQR_UHOVER),
        .xref_px(18'd0), .xref_pz(18'd0), .plot(1'b0), .clear(1'b0), .kick_on(1'b0),
        .ctl_off(1'b0), .frame(frame), .vga_hs(hs), .vga_vs(vs), .vga_r(r), .vga_g(g), .vga_b(b));
    initial begin
        $dumpfile("waves.vcd");
        $dumpvars(0, frame, hs, vs, r, g, b, hc, vc, setup_step, cordic_busy);
        repeat (3) @(negedge clk);
        rst = 1'b0;
        repeat (2 * 800 * 545) @(negedge clk);              // a full frame and the next sync
        $finish;
    end
endmodule

// ------------------------------------------------------------------ board demo: switches and kick
module tb_wave_demo;
    localparam DIV = 200;                   // shortened tick and debounce, as in sim/test_demo.py
    reg        clk = 1'b0;
    reg  [1:0] key = 2'b10;                 // KEY[0] pressed: reset
    reg  [9:0] sw = 10'd0;
    wire [9:0] ledr;
    wire [7:0] h0, h1, h2, h3, h4, h5;
    wire [3:0] r, g, b;
    wire       hs, vs;
    wire [35:0] gpio;
    pullup (gpio[0]);
    always #10 clk = ~clk;
    de10lite_demo_top #(.DIV(DIV), .DEB(20), .SLOW_DIV(2000), .KICK_TICKS(3)) u_top (
        .MAX10_CLK1_50(clk), .KEY(key), .SW(sw), .LEDR(ledr), .HEX0(h0), .HEX1(h1), .HEX2(h2),
        .HEX3(h3), .HEX4(h4), .HEX5(h5), .VGA_R(r), .VGA_G(g), .VGA_B(b), .VGA_HS(hs),
        .VGA_VS(vs), .GPIO(gpio));
    initial begin
        $dumpfile("waves.vcd");
        $dumpvars(1, tb_wave_demo);
        $dumpvars(1, u_top);
        $dumpvars(1, u_top.u_ctrl);
        $dumpvars(2, u_top.u_sys);
        repeat (3) @(negedge clk);
        key[0] = 1'b1;
        repeat (4 * DIV) @(negedge clk);
        sw[3] = 1'b1;                       // target +0.75 m
        repeat (6 * DIV) @(negedge clk);
        key[1] = 1'b0;                      // kick
        repeat (8 * DIV) @(negedge clk);
        $finish;
    end
endmodule

// Test bench for demo_vga: feeds one drone pose and a path, writes one full frame (800 x 525
// pixel periods, one line of "rgb hs vs" per period) to +out. Used by sim/test_demo_vga.py.
`timescale 1ns/1ps
`include "lqr_params.vh"
module tb_demo_vga;
    localparam W = `LQR_W, WP = `LQR_WP;
    reg clk = 0, rst = 1, plot = 0, clear = 0, kick, off;
    always #10 clk = ~clk;
    reg  [6*WP-1:0] x, x_end;
    reg  [2*W-1:0]  u;
    reg  [W-1:0]    rx, rz;
    wire frame, hs, vs;
    wire [3:0] r, g, b;
    demo_vga dut (.clk(clk), .rst(rst), .x_flat(x), .u_flat(u), .xref_px(rx), .xref_pz(rz),
                  .plot(plot), .clear(clear), .kick_on(kick), .ctl_off(off), .frame(frame),
                  .vga_hs(hs), .vga_vs(vs), .vga_r(r), .vga_g(g), .vga_b(b));

    integer fd, i, npath;
    reg [1023:0] out, pathfile;
    reg [63:0] pts [0:1023];            // {pz, px}
    initial begin
        if (!$value$plusargs("out=%s", out)) $finish;
        if (!$value$plusargs("path=%s", pathfile)) $finish;
        if (!$value$plusargs("npath=%d", npath)) $finish;
        if (!$value$plusargs("x=%h", x_end)) $finish;
        if (!$value$plusargs("u=%h", u)) $finish;
        if (!$value$plusargs("rx=%h", rx)) $finish;
        if (!$value$plusargs("rz=%h", rz)) $finish;
        if (!$value$plusargs("kick=%b", kick)) $finish;
        if (!$value$plusargs("off=%b", off)) $finish;
        $readmemh(pathfile, pts);
        x = x_end;
        repeat (4) @(negedge clk);
        rst = 0;
        // a stray point that the clear must erase, then the wipe (76800 clocks), then the path
        repeat (76900) @(negedge clk);
        plot = 1; @(negedge clk); plot = 0;
        repeat (4) @(negedge clk);
        clear = 1; @(negedge clk); clear = 0;
        repeat (76900) @(negedge clk);
        for (i = 0; i < npath; i = i + 1) begin
            x[2*WP-1:0] = pts[i];
            plot = 1; @(negedge clk); plot = 0;
            repeat (3) @(negedge clk);
        end
        x = x_end;
        // skip to the next frame start; the picture after it shows this pose
        @(posedge frame);
        fd = $fopen(out, "w");
        for (i = 0; i < 800 * 525; i = i + 1) begin
            repeat (2) @(negedge clk);
            $fwrite(fd, "%h%h%h%b%b\n", r, g, b, hs, vs);
        end
        $fclose(fd);
        $finish;
    end
endmodule

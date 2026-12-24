// 640x480 VGA picture of the planar quadrotor (4-bit RGB, DE10-Lite resistor DAC).
//
// Timing: pixel rate = clk / 2 = 25 MHz from a clock enable, no PLL, one clock domain.
//   H: 640 visible, 16 front, 96 sync, 48 back (800);  V: 480, 10, 2, 33 (525); 59.5 Hz.
//   Both syncs active low. (DE10-Lite User Manual, tables 3-9 and 3-10.)
//
// Scale: 128 pixels per metre, origin at pixel (320, 240), x right, z up: the view covers
// +-2.5 m by +-1.875 m. The drone is drawn larger than scale so its tilt is visible.
//   grid every 0.5 m, brighter axes      red cross    target
//   dim blue dots  path since the last target change (320x240, 1 bit)
//   white body, blue rotors              green bars   rotor thrusts F1 (+x side) and F2,
//                                                     128 pixels per newton
//   yellow hub     kick in progress      border       orange: controller off,
//                                                     red: drone outside the view
//
// Rotation without per-pixel multipliers: with s, c = sin, cos(theta) (frac 10, from
// cordic_sincos) the body coordinates of a pixel are
//   U =  (x - cx) c + (cy - y) s,   V = -(x - cx) s + (cy - y) c,
// so one step right adds (c, -s) and one line down adds (-s, -c). The values for pixel (0, 0)
// are computed once per frame in the vertical blanking. rst synchronous, active high.
// Verilog-2001.
`include "lqr_params.vh"
module demo_vga #(
    parameter W  = `LQR_W,
    parameter FS = `LQR_FS,
    parameter FU = `LQR_FU,
    parameter WP = `LQR_WP,
    parameter FP = `LQR_FP
) (
    input                 clk,
    input                 rst,
    input      [6*WP-1:0] x_flat,
    input      [2*W-1:0]  u_flat,
    input      [W-1:0]    xref_px,
    input      [W-1:0]    xref_pz,
    input                 plot,         // 1-cycle pulse: add the current position to the path
    input                 clear,        // 1-cycle pulse: erase the path
    input                 kick_on,
    input                 ctl_off,
    output reg            frame,        // 1-cycle pulse at the start of vertical blanking
    output reg            vga_hs,
    output reg            vga_vs,
    output reg [3:0]      vga_r,
    output reg [3:0]      vga_g,
    output reg [3:0]      vga_b
);
    // ---------------------------------------------------------------- counters
    reg       pix = 1'b0;
    reg [9:0] hc, vc;
    wire      h_end = (hc == 10'd799);
    wire      v_end = (vc == 10'd524);
    always @(posedge clk) begin
        pix <= rst ? 1'b0 : ~pix;
        if (rst) begin
            hc    <= 10'd0;
            vc    <= 10'd480;           // start in blanking, so the first frame is complete
            frame <= 1'b0;
        end else begin
            frame <= 1'b0;
            if (pix) begin
                hc <= h_end ? 10'd0 : hc + 10'd1;
                if (h_end) vc <= v_end ? 10'd0 : vc + 10'd1;
                if (hc == 10'd0 && vc == 10'd480) frame <= 1'b1;
            end
        end
    end

    // ---------------------------------------------------------------- metres -> pixels
    // round to nearest, frac FP (or FS) -> frac 7
    function signed [12:0] px_p;
        input signed [WP-1:0] v;
        reg   signed [WP:0]   t;
        begin
            t    = v + (1 <<< (FP - 8));
            px_p = t >>> (FP - 7);
        end
    endfunction
    function signed [12:0] px_s;
        input signed [W-1:0] v;
        begin
            px_s = v >>> (FS - 7);
        end
    endfunction
    wire signed [WP-1:0] st_px = x_flat[0*WP +: WP];
    wire signed [WP-1:0] st_pz = x_flat[1*WP +: WP];
    wire signed [WP-1:0] st_th = x_flat[2*WP +: WP];

    reg signed [12:0] now_x, now_y;     // current drone position on the screen
    always @(posedge clk) begin
        now_x <= 13'sd320 + px_p(st_px);
        now_y <= 13'sd240 - px_p(st_pz);
    end

    // ---------------------------------------------------------------- per-frame setup
    localparam signed [WP-1:0] PI = `LQR_NL_PI, HALF_PI = `LQR_NL_HALF_PI;
    localparam signed [WP-1:0] TWO_PI = `LQR_NL_TWO_PI;
    localparam FC = `LQR_NL_FC;

    reg  [2:0]           fs;
    reg  signed [12:0]   cx, cy, tx, ty;
    reg  signed [WP-1:0] th;
    reg                  neg, off, kick_f, coff_f;
    reg  [5:0]           len1, len2;
    reg                  c_start;
    wire                 c_busy, c_done;
    wire signed [WP-1:0] c_sin, c_cos;
    reg  signed [11:0]   s, c;                  // frac 10
    reg  signed [24:0]   xc_, xs_, yc_, ys_;    // products
    reg  signed [25:0]   u0, v0;                // body coordinates of pixel (0, 0), frac 10

    cordic_sincos #(.WC(WP)) u_cordic (
        .clk(clk), .rst(rst), .start(c_start), .z(th <<< (FC - FP)),
        .busy(c_busy), .done(c_done), .sin(c_sin), .cos(c_cos));

    // thrust bar length, 0..63 pixels
    function [5:0] bar;
        input signed [W-1:0] f;
        reg   signed [W-1:0] t;
        begin
            t   = f >>> (FU - 7);
            bar = f[W-1] ? 6'd0 : (t > 63) ? 6'd63 : t[5:0];
        end
    endfunction

    always @(posedge clk) begin
        c_start <= 1'b0;
        if (rst) begin
            fs     <= 3'd0;
            {cx, cy, tx, ty} <= 52'd0;
            {neg, off, kick_f, coff_f} <= 4'd0;
            {len1, len2} <= 12'd0;
            s <= 12'sd0;  c <= 12'sd1024;
            {u0, v0} <= 52'd0;
        end else case (fs)
            3'd0: if (frame) begin              // snapshot
                cx     <= now_x;
                cy     <= now_y;
                tx     <= 13'sd320 + px_s(xref_px);
                ty     <= 13'sd240 - px_s(xref_pz);
                th     <= st_th;
                len1   <= bar(u_flat[0 +: W]);
                len2   <= bar(u_flat[W +: W]);
                kick_f <= kick_on;
                coff_f <= ctl_off;
                neg    <= 1'b0;
                fs     <= 3'd1;
            end
            3'd1: begin                         // wrap to [-pi, pi], one turn per clock
                off <= (cx < 0) || (cx > 639) || (cy < 0) || (cy > 479);
                if (th > PI)       th <= th - TWO_PI;
                else if (th < -PI) th <= th + TWO_PI;
                else               fs <= 3'd2;
            end
            3'd2: begin                         // fold to [-pi/2, pi/2]
                if (th > HALF_PI)       begin th <= PI - th;  neg <= 1'b1; end
                else if (th < -HALF_PI) begin th <= -PI - th; neg <= 1'b1; end
                fs <= 3'd3;
            end
            3'd3: begin c_start <= 1'b1; fs <= 3'd4; end
            3'd4: if (c_done) begin
                s  <= c_sin >>> (FC - 10);
                c  <= neg ? -(c_cos >>> (FC - 10)) : (c_cos >>> (FC - 10));
                fs <= 3'd5;
            end
            3'd5: begin
                xc_ <= cx * c;  xs_ <= cx * s;  yc_ <= cy * c;  ys_ <= cy * s;
                fs  <= 3'd6;
            end
            default: begin                      // + 512: round to the nearest pixel
                u0 <= ys_ - xc_ + 26'sd512;
                v0 <= xs_ + yc_ + 26'sd512;
                fs <= 3'd0;
            end
        endcase
    end

    // ---------------------------------------------------------------- body coordinates
    reg signed [25:0] ul, vl, uc, vc_;          // start of line, current pixel (hc, vc)
    always @(posedge clk) if (pix) begin
        if (h_end) begin
            if (v_end) begin
                ul <= u0;      uc  <= u0;
                vl <= v0;      vc_ <= v0;
            end else begin
                ul <= ul - s;  uc  <= ul - s;
                vl <= vl - c;  vc_ <= vl - c;
            end
        end else begin
            uc  <= uc + c;
            vc_ <= vc_ - s;
        end
    end

    // ---------------------------------------------------------------- path memory, 320x240x1
    // No initial contents (the .pof image mode has no memory initialisation): erased after
    // reset and on `clear`, one address per clock (1.5 ms).
    (* ramstyle = "M9K, no_rw_check" *) reg path [0:76799];
    reg         wipe, plot_q;
    reg  [16:0] wipe_a, wr_a, rd_a;
    reg         wr_en, wr_d, path_q;
    wire        in_view = (now_x >= 0) && (now_x <= 639) && (now_y >= 0) && (now_y <= 479);
    always @(posedge clk) begin
        if (rst || clear) begin
            wipe   <= 1'b1;
            wipe_a <= 17'd0;
        end else if (wipe) begin
            wipe_a <= wipe_a + 17'd1;
            if (wipe_a == 17'd76799) wipe <= 1'b0;
        end
        plot_q <= plot;                         // now_x / now_y follow x_flat by one clock
        wr_en  <= wipe || (plot_q && in_view);
        wr_d   <= !wipe;
        wr_a   <= wipe ? wipe_a : now_y[8:1] * 17'd320 + {9'd0, now_x[9:1]};
        if (wr_en) path[wr_a] <= wr_d;
        // read: address registered at pixel (hc, vc), data two clocks (one pixel) later
        rd_a   <= vc[8:1] * 17'd320 + {9'd0, hc[9:1]};
        path_q <= path[rd_a];                   // past the end only while blanked
    end

    // ---------------------------------------------------------------- pixel pipeline
    // stage 1: decode against (hc, vc, uc, vc_); stage 2: colour, output registers
    wire signed [15:0] u  = uc[25:10], v = vc_[25:10];
    wire signed [15:0] au = u[15] ? -u : u;
    wire signed [12:0] dx = $signed({3'b000, hc}) - tx, dy = $signed({3'b000, vc}) - ty;
    wire signed [12:0] adx = dx[12] ? -dx : dx, ady = dy[12] ? -dy : dy;
    wire signed [15:0] mo = au - 16'sd24;                   // distance to a rotor axis
    wire        [5:0]  len = u[15] ? len2 : len1;

    reg vis1, hs1, vs1, grid1, axis1, edge1, tgt1, body1, hub1, rot1, bar1;
    always @(posedge clk) if (pix) begin
        vis1  <= (hc < 10'd640) && (vc < 10'd480);
        hs1   <= !((hc >= 10'd656) && (hc < 10'd752));
        vs1   <= !((vc >= 10'd490) && (vc < 10'd492));
        grid1 <= (hc[5:0] == 6'd0) || (vc[5:0] == 6'd48);   // 240 mod 64 = 48
        axis1 <= (hc == 10'd320) || (vc == 10'd240);
        edge1 <= (hc < 10'd6) || (hc >= 10'd634) || (vc < 10'd6) || (vc >= 10'd474);
        tgt1  <= (adx <= 12 && ady <= 1) || (ady <= 12 && adx <= 1);
        body1 <= ((au <= 24) && (v >= -2) && (v <= 2)) ||
                 ((mo >= -2) && (mo <= 2) && (v >= 0) && (v <= 6));
        hub1  <= (au <= 7) && (v >= -4) && (v <= 5);
        rot1  <= (mo >= -10) && (mo <= 10) && (v >= 7) && (v <= 8);
        bar1  <= (mo >= -2) && (mo <= 2) && (v >= 11) && (v < 11 + $signed({10'd0, len}));
    end

    reg [11:0] rgb;
    always @* begin
        if      (!vis1)                    rgb = 12'h000;
        else if (edge1 && off)             rgb = 12'hF00;
        else if (edge1 && coff_f)          rgb = 12'hF80;
        else if (hub1)                     rgb = kick_f ? 12'hFF0 : 12'hFFF;
        else if (rot1)                     rgb = 12'h6AF;
        else if (body1)                    rgb = 12'hFFF;
        else if (bar1)                     rgb = 12'h4D6;
        else if (tgt1)                     rgb = 12'hF33;
        else if (path_q)                   rgb = 12'h25A;
        else if (axis1)                    rgb = 12'h555;
        else if (grid1)                    rgb = 12'h222;
        else                               rgb = 12'h000;
    end
    always @(posedge clk) begin
        if (rst) begin
            {vga_r, vga_g, vga_b} <= 12'h000;
            vga_hs <= 1'b1;
            vga_vs <= 1'b1;
        end else if (pix) begin
            {vga_r, vga_g, vga_b} <= rgb;
            vga_hs <= hs1;
            vga_vs <= vs1;
        end
    end
endmodule

"""Reference picture of rtl/demo/demo_vga.v, drawn from the geometry with numpy.

`render` is written from the drawing's description (body coordinates by rotation, then shapes),
not from the RTL's incremental counters; only sin/cos come from the CORDIC twin so that edge
pixels agree. Pixel (0, 0) is top left; returns a 480x640 array of 12-bit colours."""
import numpy as np

from model import twin_nl
from model.params import PARAMS

BLACK, WHITE, YELLOW, RED, ORANGE = 0x000, 0xFFF, 0xFF0, 0xF00, 0xF80
ROTOR, BAR, TARGET, PATH, AXIS, GRID = 0x6AF, 0x4D6, 0xF33, 0x25A, 0x555, 0x222


def to_px(v, frac):
    """metres (integer word) -> pixels at 128 px/m, rounded to nearest."""
    s = frac - 7
    return (int(v) + (1 << (s - 1))) >> s


def sincos10(theta, f):
    n = twin_nl.make_nl_consts(f, PARAMS)
    t, neg = twin_nl.reduce_angle(int(theta), n)
    s, c = twin_nl.cordic(t << (n.FC - f.FP), n)
    s, c = s >> (n.FC - 10), c >> (n.FC - 10)
    return s, -c if neg else c


def render(x, u, xref, f, path=(), kick=False, off=False):
    cx, cy = 320 + to_px(x[0], f.FP), 240 - to_px(x[1], f.FP)
    tx, ty = 320 + (int(xref[0]) >> (f.FS - 7)), 240 - (int(xref[1]) >> (f.FS - 7))
    s, c = sincos10(x[2], f)
    Y, X = np.mgrid[0:480, 0:640]
    a = ((X - cx) * c + (cy - Y) * s + 512) >> 10       # along the arm, + towards rotor 1
    h = (-(X - cx) * s + (cy - Y) * c + 512) >> 10      # up from the arm
    img = np.full((480, 640), BLACK)
    img[(X % 64 == 0) | ((Y - 240) % 64 == 0)] = GRID
    img[(X == 320) | (Y == 240)] = AXIS
    for px, pz in path:
        i, j = 320 + to_px(px, f.FP), 240 - to_px(pz, f.FP)
        if 0 <= i < 640 and 0 <= j < 480:
            img[j // 2 * 2:j // 2 * 2 + 2, i // 2 * 2:i // 2 * 2 + 2] = PATH
    dx, dy = abs(X - tx), abs(Y - ty)
    img[((dx <= 12) & (dy <= 1)) | ((dy <= 12) & (dx <= 1))] = TARGET
    r = abs(a) - 24
    ln = np.where(a < 0, *[min(max(int(v) >> (f.FU - 7), 0), 63) for v in (u[1], u[0])])
    img[(abs(r) <= 2) & (h >= 11) & (h < 11 + ln)] = BAR
    img[((abs(a) <= 24) & (abs(h) <= 2)) | ((abs(r) <= 2) & (h >= 0) & (h <= 6))] = WHITE
    img[(abs(r) <= 10) & (h >= 7) & (h <= 8)] = ROTOR
    img[(abs(a) <= 7) & (h >= -4) & (h <= 5)] = YELLOW if kick else WHITE
    edge = (X < 6) | (X >= 634) | (Y < 6) | (Y >= 474)
    outside = not (0 <= cx < 640 and 0 <= cy < 480)
    if outside or off:
        img[edge] = RED if outside else ORANGE
    return img


def to_rgb8(img):
    return np.stack([((img >> s) & 15) * 17 for s in (8, 4, 0)], axis=-1).astype(np.uint8)

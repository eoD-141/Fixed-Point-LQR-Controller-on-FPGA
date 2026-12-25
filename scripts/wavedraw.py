"""Read VCD files and draw them as digital waveforms (used by scripts/waveforms.py).

matplotlib (requirements-study.txt) is needed only by draw(), not to read or check."""
import hashlib
import math
from bisect import bisect_right

INK, MUTED, GRID = "#1f2933", "#5f6b76", "#d5dbe1"
CTRL, FILL, EDGE = "#0b6e69", "#e3edf7", "#4a78a8"      # one-bit signals; bus cells
HOT_FILL, HOT_EDGE = "#fde8cf", "#b4590a"               # the rows a figure is about
FS_NAME, FS_VAL, FS_NOTE = 8.5, 8.0, 8.5
MONO = "DejaVu Sans Mono"


class Trace:
    """Value changes of one signal: times (ps) and values (int, or None for x/z)."""

    def __init__(self, times, values, width=1):
        self.t, self.v, self.width = times, values, width

    def at(self, t):
        """Value at time t, including a change at t itself."""
        i = bisect_right(self.t, t) - 1
        return self.v[i] if i >= 0 else None

    def map(self, fn):
        """New trace with fn applied to every known value; equal neighbours are merged."""
        ts, vs = [], []
        for t, v in zip(self.t, self.v):
            w = None if v is None else fn(v)
            if not vs or w != vs[-1]:
                ts.append(t)
                vs.append(w)
        return Trace(ts, vs, self.width)

    def field(self, lsb, width, signed=True):
        """Bits [lsb +: width], as a signed or unsigned integer."""
        def get(v):
            v = (v >> lsb) & ((1 << width) - 1)
            return v - (1 << width) if signed and v >> (width - 1) else v
        out = self.map(get)
        out.width = width
        return out

    def fixed(self, frac, lsb=0, width=None):
        """Signed fixed-point field as a float."""
        return self.field(lsb, width or self.width).map(lambda v: v / (1 << frac))

    def rises(self):
        """Times at which the signal goes to a nonzero value from 0."""
        return [t for i, t in enumerate(self.t) if self.v[i] and i and self.v[i - 1] == 0]

    def falls(self):
        return [t for i, t in enumerate(self.t) if self.v[i] == 0 and i and self.v[i - 1]]


def combine(fn, *traces):
    """Trace of fn(values...) of several traces; None if any input is unknown."""
    ts = sorted({t for tr in traces for t in tr.t})
    vs = []
    for t in ts:
        a = [tr.at(t) for tr in traces]
        vs.append(None if any(x is None for x in a) else fn(*a))
    return Trace(ts, vs, traces[0].width).map(lambda v: v)


def read_vcd(path):
    """{hierarchical name: Trace}. Times are in ps (the testbenches use a 1 ps precision)."""
    names, sigs, scope, t = {}, {}, [], 0
    with open(path) as fh:
        for line in fh:                                         # declarations
            w = line.split()
            if not w:
                continue
            if w[0] == "$timescale":
                spec = "".join(w[1:]).replace("$end", "") or next(fh).strip()
                if spec.replace(" ", "") != "1ps":
                    raise ValueError(f"{path}: timescale {spec!r}, expected 1ps")
            elif w[0] == "$scope":
                scope.append(w[2].lstrip("\\"))
            elif w[0] == "$upscope":
                scope.pop()
            elif w[0] == "$var":
                tr = sigs.setdefault(w[3], Trace([], [], int(w[2])))
                names[".".join(scope + [w[4].lstrip("\\")])] = tr
            elif w[0] == "$enddefinitions":
                break
        for line in fh:                                         # value changes
            c = line[0]
            if c == "#":
                t = int(line[1:])
                continue
            if c in "bB":
                val, code = line[1:].split()
            elif c in "01xXzZ":
                val, code = c, line[1:].strip()
            else:
                continue
            tr = sigs[code]
            v = int(val, 2) if not set(val) - {"0", "1"} else None
            if tr.t and tr.t[-1] == t:                          # delta cycles: keep the last
                tr.v[-1] = v
            else:
                tr.t.append(t)
                tr.v.append(v)
    return names


class Row:
    """One line of a figure. kind: "bit", "bus", "analog" or "head" (a group title).
    fmt gives the text of a bus value, or a tuple of texts from long to short."""

    def __init__(self, name, trace=None, kind="bit", fmt=str, hot=False, unit="", also=None):
        self.name, self.trace, self.kind = name, trace, kind
        self.fmt, self.hot, self.unit, self.also = fmt, hot, unit, also

    @property
    def height(self):                                           # inches
        return {"bit": 0.27, "bus": 0.27, "analog": 0.78, "head": 0.29}[self.kind]


class Digest:
    """Stands in for the path of a figure: draw() then only records the digest of its data."""
    value = None


def _digest(title, rows, windows, t0, unit_ps, spans):
    """Hash of what a figure shows; stored in the SVG, so a test can tell if one is out of date."""
    data = [title, windows, [(a, b, s) for a, b, s in spans]]
    for r in rows:
        data.append((r.name, r.kind, [] if r.trace is None else [
            _segments(r.trace, t0 + a * unit_ps, t0 + b * unit_ps) for a, b in windows]))
    return hashlib.sha256(repr(data).encode()).hexdigest()


def draw(path, title, rows, windows, t0, unit_ps, xlabel, spans=(), ticks=None, width=10.0,
         label_w=2.1):
    """Draw `rows` over `windows` [(a, b), ...], in units of unit_ps from time t0 (ps).

    Several windows are drawn side by side with a gap (a cut in time). spans: (a, b, text)
    measured intervals, drawn as arrows above the waveforms. ticks: x tick step.
    """
    digest = _digest(title, rows, windows, t0, unit_ps, spans)
    if isinstance(path, Digest):
        path.value = digest
        return
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "svg.hashsalt": "lqr-waves"})

    top, bottom, gap = 0.42, 0.50, 0.36
    lanes = _lanes(spans)
    span_h = 0.36 * (max(lanes) + 1) + 0.06 if lanes else 0.0
    height = top + span_h + sum(r.height for r in rows) + bottom
    fig = plt.figure(figsize=(width, height))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, width)
    ax.set_ylim(0, height)
    ax.axis("off")

    right = 0.22
    per = (width - label_w - right - gap * (len(windows) - 1)) / sum(b - a for a, b in windows)
    starts, x = [], label_w
    for a, b in windows:
        starts.append(x)
        x += (b - a) * per + gap

    def place(u, win):
        return starts[win] + (u - windows[win][0]) * per

    def find(u):
        for i, (a, b) in enumerate(windows):
            if a - 1e-9 <= u <= b + 1e-9:
                return place(u, i)
        raise ValueError(f"{path}: {u} is outside the drawn windows")

    y_rows = height - top - span_h
    y_end = bottom
    ax.text(0.12, height - 0.14, title, fontsize=10.5, color=INK, va="top", ha="left")

    # time grid and axis
    step = ticks or _nice(sum(b - a for a, b in windows) / 14)
    for i, (a, b) in enumerate(windows):
        n = -(-a // step)
        ax.plot([place(a, i), place(b, i)], [y_end, y_end], color=MUTED, lw=0.7)
        while n * step <= b + 1e-9:
            xx = place(n * step, i)
            ax.plot([xx, xx], [y_end, y_rows], color=GRID, lw=0.6, zorder=0)
            ax.text(xx, y_end - 0.05, f"{n * step + 0.0:g}", fontsize=FS_VAL, color=MUTED, ha="center",
                    va="top")
            n += 1
        if i:
            for dx in (-0.045, 0.045):
                xm = place(a, i) - gap / 2 + dx
                ax.plot([xm - 0.04, xm + 0.04], [y_end - 0.09, y_end + 0.09], color=MUTED, lw=0.9)
    ax.text(label_w + (width - label_w - right) / 2, 0.08, xlabel, fontsize=FS_NOTE, color=MUTED,
            ha="center", va="bottom")

    # measured intervals
    for (a, b, text), lane in zip(spans, lanes):
        xa, xb = find(a), find(b)
        y = y_rows + 0.12 + 0.36 * lane
        ax.annotate("", (xa, y), (xb, y), arrowprops=dict(arrowstyle="<|-|>", color=HOT_EDGE,
                    lw=0.9, shrinkA=0, shrinkB=0, mutation_scale=7))
        for xx in (xa, xb):
            ax.plot([xx, xx], [y_end, y], color=HOT_EDGE, lw=0.7, ls=(0, (3, 2)), zorder=0.5)
        half = len(text) * 0.033
        xm = min(max((xa + xb) / 2, label_w + half), width - right - half)
        ax.text(xm, y + 0.045, text, fontsize=FS_NOTE, color=HOT_EDGE, ha="center", va="bottom")

    y = y_rows
    for r in rows:
        y -= r.height
        if r.kind == "head":
            ax.text(0.12, y + 0.06, r.name, fontsize=FS_NAME, color=MUTED, va="bottom",
                    fontweight="bold")
            continue
        ax.text(label_w - (0.6 if r.kind == "analog" else 0.12), y + r.height / 2, r.name, fontsize=FS_NAME, color=INK,
                family=MONO, ha="right", va="center")
        for i, (a, b) in enumerate(windows):
            seg = _segments(r.trace, t0 + a * unit_ps, t0 + b * unit_ps)
            pts = [(place((ta - t0) / unit_ps, i), place((tb - t0) / unit_ps, i), v)
                   for ta, tb, v in seg]
            if r.kind == "bit":
                _bit(ax, pts, y, r)
            elif r.kind == "bus":
                _bus(ax, pts, y, r)
        if r.kind == "analog":
            _analog(ax, r, y, windows, place, t0, unit_ps, width - right)
    fig.savefig(path, format="svg", metadata={"Date": None, "Creator": None,
                                                "Description": f"data sha256 {digest}"})
    plt.close(fig)


def _lanes(spans):
    """Lane per span: overlapping spans are stacked, the longest on top."""
    lanes = {}
    for k in sorted(range(len(spans)), key=lambda k: spans[k][1] - spans[k][0]):
        a, b, _ = spans[k]
        lanes[k] = max((lanes[j] + 1 for j in lanes if a < spans[j][1] and b > spans[j][0]),
                       default=0)
    return [lanes[k] for k in range(len(spans))]


def _nice(v):
    for m in (0.01, 0.02, 0.05, 0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000):
        if m >= v:
            return m
    return v


def _segments(tr, ta, tb):
    out, t, i = [], ta, bisect_right(tr.t, ta)
    v = tr.at(ta)
    while i < len(tr.t) and tr.t[i] < tb:
        out.append((t, tr.t[i], v))
        t, v = tr.t[i], tr.v[i]
        i += 1
    out.append((t, tb, v))
    return out


def _bit(ax, pts, y, r):
    from matplotlib.collections import PolyCollection
    lo, hi = y + 0.055, y + 0.215
    color = HOT_EDGE if r.hot else (MUTED if r.name == "clk" else CTRL)
    xs, ys, fills = [], [], []
    for xa, xb, v in pts:
        if v is None:
            ax.add_collection(PolyCollection([[(xa, lo), (xb, lo), (xb, hi), (xa, hi)]],
                                             facecolors=GRID, linewidths=0))
            xs += [xa, xb]                              # not set yet: grey band
            ys += [math.nan] * 2
            continue
        lv = hi if v else lo
        xs += [xa, xb]
        ys += [lv, lv]
        if v and r.name != "clk":
            fills.append([(xa, lo), (xb, lo), (xb, hi), (xa, hi)])
    if fills:
        ax.add_collection(PolyCollection(fills, facecolors=color, alpha=0.16, linewidths=0))
    ax.plot(xs, ys, color=color, lw=1.1, solid_joinstyle="miter")


def _bus(ax, pts, y, r):
    from matplotlib.collections import LineCollection, PolyCollection
    lo, mid, hi = y + 0.035, y + 0.135, y + 0.235
    fill, edge = (HOT_FILL, HOT_EDGE) if r.hot else (FILL, EDGE)
    polys, idle = [], []
    for xa, xb, v in pts:
        s = min(0.035, (xb - xa) / 2)
        texts = None if v is None else r.fmt(v)
        if texts in (None, ""):                          # unknown, or nothing to show
            idle.append([(xa, mid), (xb, mid)])
            continue
        polys.append([(xa, mid), (xa + s, hi), (xb - s, hi), (xb, mid), (xb - s, lo),
                      (xa + s, lo)])
        options = [(t, size) for t in ([texts] if isinstance(texts, str) else texts)
                   for size in (FS_VAL, 6.5)]
        for text, size in options:                      # the first that fits; else no text
            if len(text) * 0.0086 * size + 0.025 <= xb - xa:
                ax.text((xa + xb) / 2, mid - 0.005, text, fontsize=size, color=INK, family=MONO,
                        ha="center", va="center_baseline", zorder=3)
                break
    if polys:
        ax.add_collection(PolyCollection(polys, facecolors=fill, edgecolors=edge, linewidths=0.8))
    if idle:
        ax.add_collection(LineCollection(idle, colors=MUTED, linewidths=0.8))


def _analog(ax, r, y, windows, place, t0, unit_ps, x_right):
    traces = [(r.trace, HOT_EDGE if r.hot else EDGE, "-")]
    if r.also is not None:
        traces.append((r.also, MUTED, (0, (4, 2))))
    vals = [v for tr, _, _ in traces for a, b in windows
            for _, _, v in _segments(tr, t0 + a * unit_ps, t0 + b * unit_ps) if v is not None]
    vmin, vmax = min(vals), max(vals)
    rng = (vmax - vmin) or 1.0
    lo, hi = y + 0.09, y + r.height - 0.09
    for tr, color, ls in traces:
        for i, (a, b) in enumerate(windows):
            xs, ys = [], []
            for ta, tb, v in _segments(tr, t0 + a * unit_ps, t0 + b * unit_ps):
                if v is None:
                    continue
                yy = lo + (v - vmin) / rng * (hi - lo)
                xs += [place((ta - t0) / unit_ps, i), place((tb - t0) / unit_ps, i)]
                ys += [yy, yy]
            ax.plot(xs, ys, color=color, lw=1.1, ls=ls, zorder=2 if ls == "-" else 1.9)
    x_lab = place(windows[0][0], 0) - 0.05
    for v, yy in ((vmin, lo), (vmax, hi)):              # the range the row spans
        ax.text(x_lab, yy, f"{v:.3g}", fontsize=7.5, color=MUTED, ha="right", va="center")

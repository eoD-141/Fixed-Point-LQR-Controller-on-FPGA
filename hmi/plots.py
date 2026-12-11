"""Live plots: positions, angle, thrusts and the fixed-point vs float error."""
import numpy as np
import pyqtgraph as pg

C = {"px": (90, 160, 255), "pz": (80, 220, 120), "th": (255, 200, 60),
     "F1": (90, 160, 255), "F2": (255, 120, 90), "rtl": (230, 80, 230)}
ERR_FLOOR = 1e-9            # log axis: errors below this are drawn at the floor
OVERLAY_POINTS = 150        # RTL dots per curve
MAX_POINTS = 2500           # per curve per frame (stride decimation keeps frames fast)


def _dash(c):
    return pg.mkPen(c, width=1, style=pg.QtCore.Qt.DashLine)


class LivePlots(pg.GraphicsLayoutWidget):
    def __init__(self, F_max: float, parent=None):
        super().__init__(parent)
        self.F_max = F_max
        self.p_pos = self.addPlot(row=0, col=0, title="Position (m)")
        self.p_ang = self.addPlot(row=1, col=0, title="Pitch angle θ (deg)")
        self.p_thr = self.addPlot(row=2, col=0, title="Rotor thrust (N)")
        self.p_err = self.addPlot(row=3, col=0, title="|fixed point − float| position error (m, log scale)")
        self.plots = (self.p_pos, self.p_ang, self.p_thr, self.p_err)
        for p in self.plots:
            p.showGrid(x=True, y=True, alpha=0.25)
            p.setClipToView(True)
            p.setDownsampling(auto=True, mode="peak")
            p.addLegend(offset=(-5, 5), labelTextSize="8pt")
            if p is not self.p_pos:
                p.setXLink(self.p_pos)
        self.p_err.setLabel("bottom", "time", units="s")
        # log10 of the error on a linear axis with decade ticks: pyqtgraph's own log mode
        # crowds the labels when the data spans less than a decade
        ax = self.p_err.getAxis("left")
        ax.setTickSpacing(major=1, minor=1)
        ax.tickStrings = lambda values, scale, spacing: [f"1e{v:.0f}" for v in values]
        self.c = {
            "px": self.p_pos.plot(pen=pg.mkPen(C["px"], width=1), name="px"),
            "pz": self.p_pos.plot(pen=pg.mkPen(C["pz"], width=1), name="pz"),
            "px_ref": self.p_pos.plot(pen=_dash(C["px"]), name="px ref"),
            "pz_ref": self.p_pos.plot(pen=_dash(C["pz"]), name="pz ref"),
            "th": self.p_ang.plot(pen=pg.mkPen(C["th"], width=1), name="θ"),
            "F1": self.p_thr.plot(pen=pg.mkPen(C["F1"], width=1), name="F1"),
            "F2": self.p_thr.plot(pen=pg.mkPen(C["F2"], width=1), name="F2"),
            "ex": self.p_err.plot(pen=pg.mkPen(C["px"], width=1), name="px"),
            "ez": self.p_err.plot(pen=pg.mkPen(C["pz"], width=1), name="pz"),
        }
        for v in (0.0, F_max):
            self.p_thr.addLine(y=v, pen=_dash((160, 160, 160)))
        # RTL overlay (Plan 3): drawn only when set_overlay gets data
        sym = dict(pen=None, symbol="o", symbolSize=4, symbolBrush=C["rtl"], symbolPen=None)
        self.o = {
            "px": self.p_pos.plot(**sym),
            "pz": self.p_pos.plot(**sym),
            "th": self.p_ang.plot(**sym),
            "F1": self.p_thr.plot(**sym),
            "F2": self.p_thr.plot(**sym),
        }
        self._legend_items = ((self.p_pos, self.o["px"]), (self.p_ang, self.o["th"]),
                              (self.p_thr, self.o["F1"]))
        self._overlay = None

    def update_plots(self, a: dict, window_s: float = 10.0):
        """a: Engine.history.arrays(). Shows the last window_s seconds."""
        t = a["t"]
        if len(t) == 0:
            for c in self.c.values():
                c.setData([], [])
            return
        sel = np.flatnonzero(t >= t[-1] - window_s)
        sel = sel[::max(1, len(sel) // MAX_POINTS)]
        t = t[sel]
        x, xr, u, xf = a["x"][sel], a["x_ref"][sel], a["u"][sel], a["x_float"][sel]
        c = self.c
        c["px"].setData(t, x[:, 0])
        c["pz"].setData(t, x[:, 1])
        c["px_ref"].setData(t, xr[:, 0])
        c["pz_ref"].setData(t, xr[:, 1])
        c["th"].setData(t, np.degrees(x[:, 2]))
        c["F1"].setData(t, u[:, 0])
        c["F2"].setData(t, u[:, 1])
        err = np.log10(np.maximum(np.abs(x[:, :2] - xf[:, :2]), ERR_FLOOR))
        c["ex"].setData(t, err[:, 0])
        c["ez"].setData(t, err[:, 1])
        lo, hi = np.floor(err.min()), np.ceil(err.max())
        self.p_err.setYRange(lo, max(hi, lo + 2), padding=0)
        self.p_pos.setXRange(max(t[-1] - window_s, 0.0), max(t[-1], window_s), padding=0)

    def set_overlay(self, a):
        """RTL traces dict(t, x (n x 6), u (n x 2)) in physical units, or None to clear."""
        self._overlay = a
        for plot, item in self._legend_items:
            plot.legend.removeItem(item)
            if a is not None:
                plot.legend.addItem(item, "RTL")
        if a is None:
            for o in self.o.values():
                o.setData([], [])
            return
        step = max(1, len(a["t"]) // OVERLAY_POINTS)     # dots, so the live line stays visible
        t, x, u = a["t"][::step], a["x"][::step], a["u"][::step]
        t_u = a.get("t_u", a["t"])[::step]
        self.o["px"].setData(t, x[:, 0])
        self.o["pz"].setData(t, x[:, 1])
        self.o["th"].setData(t, np.degrees(x[:, 2]))
        self.o["F1"].setData(t_u, u[:, 0])
        self.o["F2"].setData(t_u, u[:, 1])

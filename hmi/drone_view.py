"""Drone view: the planar quadrotor in the x-z plane, its target, thrusts and trail."""
import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Signal

from model import params

DRAW_SCALE = 4.0            # the 6.5 cm drone is drawn 4x larger so it is visible
TRAIL_S = 2.0               # seconds of trail
ARROW_M = 0.25              # thrust arrow length (m) at F_max


class DroneView(pg.PlotWidget):
    """Click anywhere in the arena to move the target: emits target_clicked(px, pz) in metres."""
    target_clicked = Signal(float, float)

    def __init__(self, arena: dict, parent=None):
        super().__init__(parent)
        self.arena = arena
        self.setAspectLocked(True)
        self.showGrid(x=True, y=True, alpha=0.25)
        self.setLabel("bottom", "px", units="m")
        self.setLabel("left", "pz", units="m")
        (x0, x1), (z0, z1) = arena["px"], arena["pz"]
        self.setRange(xRange=(x0 - 0.3, x1 + 0.3), yRange=(z0 - 0.3, z1 + 0.3), padding=0)
        self.setMouseEnabled(False, False)
        self.hideButtons()
        self.setMenuEnabled(False)
        box = pg.PlotDataItem([x0, x1, x1, x0, x0], [z0, z0, z1, z1, z0],
                              pen=pg.mkPen((120, 120, 120), width=1, style=pg.QtCore.Qt.DashLine))
        self.addItem(box)
        self.trail = self.plot(pen=pg.mkPen((90, 160, 255, 110), width=2))
        self.ghost = self.plot(pen=pg.mkPen((255, 170, 0, 150), width=2,
                                            style=pg.QtCore.Qt.DotLine))
        self.body = self.plot(pen=pg.mkPen((230, 230, 230), width=5))
        self.rotors = pg.ScatterPlotItem(size=11, brush=pg.mkBrush(90, 160, 255),
                                         pen=pg.mkPen("w"))
        self.addItem(self.rotors)
        self.arrows = [self.plot(pen=pg.mkPen((80, 220, 120), width=3)) for _ in range(2)]
        self.target = pg.ScatterPlotItem(size=26, symbol="o", pen=pg.mkPen((255, 80, 80), width=2),
                                         brush=None)
        self.target.setZValue(-1)                     # under the drone when on target
        self.addItem(self.target)
        self.legend = pg.TextItem(f"drone drawn {DRAW_SCALE:g}x size · orange: float reference",
                                  color=(170, 170, 170), anchor=(0, 0))
        self.legend.setPos(x0 - 0.25, z1 + 0.28)
        self.addItem(self.legend)
        self.scene().sigMouseClicked.connect(self._clicked)

    def keyPressEvent(self, ev):
        ev.ignore()            # arrow keys etc. go to the main window, not to view scrolling

    def _clicked(self, ev):
        if ev.button() != pg.QtCore.Qt.LeftButton or ev.double():
            return
        p = self.getPlotItem().vb.mapSceneToView(ev.scenePos())
        self.target_clicked.emit(float(p.x()), float(p.y()))

    @staticmethod
    def _geometry(x):
        L = params.PARAMS["L"] * DRAW_SCALE
        th = float(x[2])
        axis = np.array([np.cos(th), np.sin(th)])
        c = np.array([x[0], x[1]], float)
        return c + L * axis, c - L * axis, np.array([-np.sin(th), np.cos(th)])

    def update_view(self, x, x_ref, u, F_max: float, trail=None, x_float=None, d=(0.0, 0.0)):
        """x, x_ref: 6 physical states; u: [F1, F2] in N (controller); d: disturbance in N,
        drawn added to the thrust arrows so kicks are visible; trail: (px, pz) arrays."""
        r1, r2, up = self._geometry(x)
        self.body.setData([r2[0], r1[0]], [r2[1], r1[1]])
        self.rotors.setData([r1[0], r2[0]], [r1[1], r2[1]])
        for arrow, r, f in ((self.arrows[0], r1, u[0] + d[0]), (self.arrows[1], r2, u[1] + d[1])):
            tip = r + up * ARROW_M * max(float(f), 0.0) / F_max
            arrow.setData([r[0], tip[0]], [r[1], tip[1]])
        self.target.setData([x_ref[0]], [x_ref[1]])
        if trail is not None:
            self.trail.setData(trail[0], trail[1])
        if x_float is not None:
            g1, g2, _ = self._geometry(x_float)
            self.ghost.setData([g2[0], g1[0]], [g2[1], g1[1]])

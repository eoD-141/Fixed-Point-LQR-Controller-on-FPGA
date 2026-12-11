"""HMI main window: drone view | live plots | controls, driven by a 30 Hz timer.

    python -m hmi
"""
import sys

import numpy as np
from PySide6.QtCore import QElapsedTimer, Qt, QTimer
from PySide6.QtGui import QFont, QKeySequence, QShortcut
from PySide6.QtWidgets import (QApplication, QFileDialog, QLabel, QMainWindow, QPushButton,
                               QScrollArea, QSplitter)

from hmi.controls import ControlPanel
from hmi.drone_view import TRAIL_S, DroneView
from hmi.engine import ARENA, STATE_NAMES, TS, Engine
from hmi.plots import LivePlots

FRAME_MS = 33                 # ~30 frames per second
MAX_DT_S = 0.1                # a late frame catches up at most this much wall time
MAX_TICKS_PER_FRAME = 400     # = MAX_DT_S * 4x / Ts: the fastest speed still keeps real time
WINDOW_S = 10.0               # plot window
NUDGE_M = 0.1                 # arrow keys move the target by this much


class MainWindow(QMainWindow):
    def __init__(self, engine: Engine = None):
        super().__init__()
        self.setWindowTitle("Fixed-point LQR quadrotor — live (bit-exact twin)")
        self.engine = engine or Engine()
        self.F_max = self.engine.p["F_max"]
        self.speed = 1.0
        self.running = True
        self._carry = 0.0

        self.view = DroneView(ARENA)
        self.plots = LivePlots(self.F_max)
        self.controls = ControlPanel()
        scroll = QScrollArea()
        scroll.setWidget(self.controls)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(360)
        self.readout = QLabel("")
        self.readout.setFont(QFont("monospace", 9))
        self.readout.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.readout.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        left = QSplitter(Qt.Vertical)
        left.addWidget(self.view)
        left.addWidget(self.readout)
        left.setStretchFactor(0, 1)
        left.setStretchFactor(1, 0)
        split = QSplitter(Qt.Horizontal)
        for w in (left, self.plots, scroll):
            split.addWidget(w)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 4)
        split.setStretchFactor(2, 0)
        self.setCentralWidget(split)
        self.status = QLabel("")
        self.statusBar().addWidget(self.status, 1)
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1500, avail.width() - 40), min(850, avail.height() - 60))

        c = self.controls
        c.run_toggled.connect(self.set_running)
        c.reset_clicked.connect(self.reset)
        c.speed_changed.connect(self.set_speed)
        c.setpoint_changed.connect(self.set_target)
        self.view.target_clicked.connect(self.set_target)
        c.kick.connect(self.kick)
        c.tuning_changed.connect(self.retune)
        c.word_length_changed.connect(self.set_word_length)
        c.mode_changed.connect(self.set_mode)
        c.clear_flags_clicked.connect(self._clear_flags)
        c.export_clicked.connect(self.export)
        c.run_btn.setChecked(True)
        self._shortcuts()
        c.show_formats(self.engine.fmt, self.engine.consts.K)

        self._clock = QElapsedTimer()
        self._clock.start()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._on_timer)
        self.timer.start(FRAME_MS)
        self.redraw()

    def _shortcuts(self):
        """Ctrl+E is a real shortcut. The single keys are handled in keyPressEvent, which only
        sees keys the focused widget does not use, so typing in a spin box or moving a slider
        with the arrow keys never flies the drone. Buttons take no focus, and the drone view
        holds it by default, so the keys work after any click."""
        c = self.controls
        self._keys = {
            Qt.Key_Space: lambda: c.run_btn.toggle(),
            Qt.Key_R: self.reset,
            Qt.Key_A: lambda: c.kick_buttons["Push left"].click(),
            Qt.Key_D: lambda: c.kick_buttons["Push right"].click(),
            Qt.Key_W: lambda: c.kick_buttons["Gust up"].click(),
            Qt.Key_S: lambda: c.kick_buttons["Gust down"].click(),
            Qt.Key_Left: lambda: self.nudge(-NUDGE_M, 0),
            Qt.Key_Right: lambda: self.nudge(NUDGE_M, 0),
            Qt.Key_Up: lambda: self.nudge(0, NUDGE_M),
            Qt.Key_Down: lambda: self.nudge(0, -NUDGE_M),
        }
        self._export_sc = QShortcut(QKeySequence("Ctrl+E"), self)
        self._export_sc.activated.connect(self.export)
        for b in c.findChildren(QPushButton):
            b.setFocusPolicy(Qt.NoFocus)
        self.view.setFocusPolicy(Qt.StrongFocus)
        self.view.target_clicked.connect(lambda *_: self.view.setFocus())
        self.view.setFocus()

    def keyPressEvent(self, ev):
        fn = self._keys.get(ev.key()) if not (ev.modifiers() & ~Qt.KeypadModifier) else None
        if fn is None:
            super().keyPressEvent(ev)
            return
        fn()
        ev.accept()

    # -------------------------------------------------------------- commands
    def set_running(self, on: bool):
        self.running = bool(on)
        self._carry = 0.0

    def set_speed(self, s: float):
        self.speed = float(s)

    def set_target(self, px: float, pz: float):
        px, pz = self.engine.set_setpoint(px, pz)
        self.controls.show_setpoint(px, pz)
        self.redraw()

    def nudge(self, dx, dz):
        r = self.engine.x_ref_phys
        self.set_target(r[0] + dx, r[1] + dz)

    def kick(self, d1, d2):
        self.engine.kick(d1, d2)

    def retune(self, t):
        e = self.engine
        n = len(e.segments)
        if not e.set_tuning(t):
            self.controls.set_tuning(e.tuning)
            self.controls.show_message(e.last_error)
            return
        new = "; formats changed, new segment" if len(e.segments) > n else ""
        self.controls.show_message(f"gains recomputed{new}")
        self.controls.show_formats(e.fmt, e.consts.K)

    def set_word_length(self, W: int):
        self._reformat(self.engine.set_word_length(W))

    def set_mode(self, mode: str):
        self._reformat(self.engine.set_mode(mode))

    def _reformat(self, ok):
        e = self.engine
        self.controls.show_message(e.last_error if not ok else
                                   f"W={e.fmt.W}, {e.fmt.mode}: new segment")
        self.controls.show_formats(e.fmt, e.consts.K)
        self.redraw()

    def reset(self):
        self.engine.reset()
        self._carry = 0.0
        self.controls.show_setpoint(0.0, 0.0)
        self.controls.show_message("reset: hover at the origin")
        self.plots.set_overlay(None)
        self.redraw()

    def _clear_flags(self):
        self.engine.clear_flags()
        self.redraw()

    def export(self):
        path, _ = QFileDialog.getSaveFileName(self, "Export run", "lqr_run.csv", "CSV (*.csv)")
        if path:
            self.engine.export_csv(path)
            self.controls.show_message(f"exported {path}")

    # ------------------------------------------------------------------ loop
    def _on_timer(self):
        dt = min(self._clock.restart() / 1000.0, MAX_DT_S)
        self.advance(dt)

    def advance(self, dt_s: float):
        """Advance the simulation by dt_s of wall-clock time at the current speed, redraw."""
        if self.running:
            want = dt_s * self.speed / TS + self._carry
            n = int(want)
            self._carry = want - n
            if n > MAX_TICKS_PER_FRAME:
                n, self._carry = MAX_TICKS_PER_FRAME, 0.0
            self.engine.step(n)
        self.redraw()

    def redraw(self):
        e = self.engine
        a = e.history.arrays(last=int(WINDOW_S / TS))
        self.plots.update_plots(a, WINDOW_S)
        if len(a["t"]):
            k = int(TRAIL_S / TS)
            self.view.update_view(a["x"][-1], a["x_ref"][-1], a["u"][-1], self.F_max,
                                  trail=(a["x"][-k:, 0], a["x"][-k:, 1]),
                                  x_float=a["x_float"][-1], d=a["d"][-1])
        else:
            u_hover = np.array(e.consts.u_hover, float) * 2.0 ** -e.fmt.FU
            self.view.update_view(e.x_phys, e.x_ref_phys, u_hover, self.F_max)
        self.controls.show_flags(e.sticky_flags)
        self._update_readout(a)
        f = e.fmt
        self.status.setText(
            f"t = {e.tick * TS:.3f} s   tick {e.tick}   speed {self.speed:g}x"
            f"{'' if self.running else ' (paused)'}   W={f.W} {f.mode}   "
            f"segment {len(e.segments)}   live: bit-exact twin")


    UNITS = ("m", "m", "deg", "m/s", "m/s", "deg/s")

    def _update_readout(self, a):
        e = self.engine
        if not len(a["t"]):
            self.readout.setText("")
            return
        x, xf, u = a["x"][-1], a["x_float"][-1], a["u"][-1]
        deg = np.array([1, 1, 180 / np.pi, 1, 1, 180 / np.pi])
        lines = [f"{'':6}{'fixed (twin)':>14}{'float':>12}"]
        for i, n in enumerate(STATE_NAMES):
            lines.append(f"{n:<6}{x[i] * deg[i]:>11.4f} {self.UNITS[i]:<5}{xf[i] * deg[i]:>9.4f}")
        lines.append(f"F1, F2  {u[0]:.4f}  {u[1]:.4f} N")
        lines.append(f"K (float; stored as Q{e.fmt.W}.{e.fmt.FK}):")
        for r in range(2):
            lines.append(" ".join(f"{v:8.3f}" for v in e.K_float[r]))
        self.readout.setText("\n".join(lines))


def main(argv=None):
    app = QApplication.instance() or QApplication(sys.argv if argv is None else argv)
    w = MainWindow()
    w.show()
    return app.exec()

"""Control panel: run/pause, setpoint, disturbances, Q/R tuning, fixed-point settings, export."""
import math

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QGroupBox,
                               QHBoxLayout, QLabel, QPushButton, QSlider, QSpinBox, QVBoxLayout,
                               QWidget)

from hmi.engine import ARENA, TUNE_MAX, TUNE_MIN, Tuning
from model import formats, twin

SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0)
SLIDER_STEPS = 200                     # 0..200, 100 = x1, log scale
TUNE_FIELDS = (("q_pos", "Position weight (Q px, pz)"), ("q_ang", "Angle weight (Q θ)"),
               ("q_vel", "Velocity weight (Q vx, vz)"), ("q_rate", "Rate weight (Q ω)"),
               ("r", "Thrust effort (R)"))
FLAGS = ((twin.FLAG_ERR_SAT, "err sat", "x − x_ref saturated to the state format"),
         (twin.FLAG_OUT_SAT, "out sat", "K·e or u_ff − K·e saturated to the thrust format"),
         (twin.FLAG_CLAMP, "clamp", "a thrust hit 0 or F_max and was clamped"),
         (twin.FLAG_PLANT_SAT, "plant sat", "a plant state saturated to WP bits"))
LAMP_OFF, LAMP_ON = "background:#333;color:#888", "background:#c33;color:white"


def slider_to_mult(v: int) -> float:
    lo, hi = math.log10(TUNE_MIN), math.log10(TUNE_MAX)
    return 10 ** (lo + (hi - lo) * v / SLIDER_STEPS)


def mult_to_slider(m: float) -> int:
    lo, hi = math.log10(TUNE_MIN), math.log10(TUNE_MAX)
    return round((math.log10(m) - lo) / (hi - lo) * SLIDER_STEPS)


class ControlPanel(QWidget):
    run_toggled = Signal(bool)
    reset_clicked = Signal()
    speed_changed = Signal(float)
    setpoint_changed = Signal(float, float)
    kick = Signal(float, float)
    tuning_changed = Signal(object)          # Tuning
    word_length_changed = Signal(int)
    mode_changed = Signal(str)
    pmode_changed = Signal(str)
    clear_flags_clicked = Signal()
    export_clicked = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.addWidget(self._sim_box())
        lay.addWidget(self._setpoint_box())
        lay.addWidget(self._kick_box())
        lay.addWidget(self._tune_box())
        lay.addWidget(self._fxp_box())
        self.msg = QLabel("")
        self.msg.setWordWrap(True)
        lay.addWidget(self.msg)
        lay.addStretch(1)
        self.setMinimumWidth(320)

    # ---------------------------------------------------------------- groups
    def _sim_box(self):
        g = QGroupBox("Simulation")
        h = QHBoxLayout(g)
        self.run_btn = QPushButton("Run")
        self.run_btn.setCheckable(True)
        self.run_btn.setToolTip("Run / pause (Space)")
        self.run_btn.toggled.connect(self._run_toggled)
        rst = QPushButton("Reset")
        rst.setToolTip("Back to hover at the origin (R)")
        rst.clicked.connect(self.reset_clicked)
        self.speed = QComboBox()
        for s in SPEEDS:
            self.speed.addItem(f"{s:g}x", s)
        self.speed.setCurrentIndex(SPEEDS.index(1.0))
        self.speed.setToolTip("Simulation speed relative to real time (Ts = 1 ms)")
        self.speed.currentIndexChanged.connect(lambda i: self.speed_changed.emit(SPEEDS[i]))
        for w in (self.run_btn, rst, QLabel("Speed"), self.speed):
            h.addWidget(w)
        return g

    def _run_toggled(self, on):
        self.run_btn.setText("Pause" if on else "Run")
        self.run_toggled.emit(on)

    def _setpoint_box(self):
        g = QGroupBox("Target (or click in the drone view)")
        h = QHBoxLayout(g)
        self.sp = []
        for name in ("px", "pz"):
            s = QDoubleSpinBox()
            s.setRange(*ARENA[name])
            s.setSingleStep(0.1)
            s.setDecimals(2)
            s.setSuffix(" m")
            s.setKeyboardTracking(False)
            h.addWidget(QLabel(name))
            h.addWidget(s)
            self.sp.append(s)
        go = QPushButton("Go")
        go.clicked.connect(self._emit_setpoint)
        for s in self.sp:
            s.editingFinished.connect(self._emit_setpoint)
        h.addWidget(go)
        return g

    def _emit_setpoint(self):
        self.setpoint_changed.emit(self.sp[0].value(), self.sp[1].value())

    def show_setpoint(self, px, pz):
        for s, v in zip(self.sp, (px, pz)):
            s.blockSignals(True)
            s.setValue(v)
            s.blockSignals(False)

    def _kick_box(self):
        g = QGroupBox("Disturbance (20 ms thrust kick)")
        grid = QGridLayout(g)
        self.strength = QDoubleSpinBox()
        self.strength.setRange(0.01, 0.30)
        self.strength.setSingleStep(0.01)
        self.strength.setValue(0.20)
        self.strength.setToolTip("Thrust disturbance added for 20 ms (hover thrust is 0.13 N per rotor)")
        self.strength.setSuffix(" N")
        grid.addWidget(QLabel("Strength"), 0, 0)
        grid.addWidget(self.strength, 0, 1)
        # F1 is the rotor on the +x side. F1 up / F2 down tilts the drone to +theta, which
        # tips the thrust towards -x (x'' = -g*theta), so it pushes the drone left.
        buttons = (("Push left (A)", 1, -1), ("Push right (D)", -1, 1),
                   ("Gust up (W)", 1, 1), ("Gust down (S)", -1, -1))
        self.kick_buttons = {}
        for i, (label, s1, s2) in enumerate(buttons):
            b = QPushButton(label)
            b.clicked.connect(lambda _=False, a=s1, c=s2: self.do_kick(a, c))
            grid.addWidget(b, 1 + i // 2, i % 2)
            self.kick_buttons[label.split(" (")[0]] = b
        return g

    def do_kick(self, s1, s2):
        v = self.strength.value()
        self.kick.emit(s1 * v, s2 * v)

    def _tune_box(self):
        g = QGroupBox("LQR tuning (multiplies Bryson's-rule Q, R)")
        form = QFormLayout(g)
        self.sliders, self.slider_labels = {}, {}
        # keyboard / page steps and key auto-repeat retune once, 250 ms after the last change
        self._tune_timer = QTimer(self)
        self._tune_timer.setSingleShot(True)
        self._tune_timer.setInterval(250)
        self._tune_timer.timeout.connect(self._emit_tuning)
        for key, label in TUNE_FIELDS:
            s = QSlider(Qt.Horizontal)
            s.setRange(0, SLIDER_STEPS)
            s.setValue(SLIDER_STEPS // 2)
            s.setToolTip(f"{label}: x{TUNE_MIN:g} .. x{TUNE_MAX:g}, log scale; applied on release")
            lab = QLabel("x1")
            lab.setMinimumWidth(48)
            s.valueChanged.connect(lambda v, l=lab: l.setText(f"x{slider_to_mult(v):.3g}"))
            s.sliderReleased.connect(self._emit_tuning)
            s.valueChanged.connect(lambda _v, sl=s: None if sl.isSliderDown() else
                                   self._tune_timer.start())
            row = QHBoxLayout()
            row.addWidget(s)
            row.addWidget(lab)
            form.addRow(label, row)
            self.sliders[key], self.slider_labels[key] = s, lab
        d = QPushButton("Defaults")
        d.clicked.connect(self.reset_tuning)
        form.addRow(d)
        return g

    def tuning(self) -> Tuning:
        return Tuning(**{k: slider_to_mult(s.value()) for k, s in self.sliders.items()})

    def set_tuning(self, t: Tuning):
        """Move the sliders to t without emitting tuning_changed."""
        for k, s in self.sliders.items():
            s.blockSignals(True)
            s.setValue(mult_to_slider(getattr(t, k)))
            s.blockSignals(False)
            self.slider_labels[k].setText(f"x{slider_to_mult(s.value()):.3g}")

    def reset_tuning(self):
        self.set_tuning(Tuning())
        self._emit_tuning()

    def _emit_tuning(self):
        self._tune_timer.stop()
        self.tuning_changed.emit(self.tuning())

    def _fxp_box(self):
        g = QGroupBox("Fixed point")
        form = QFormLayout(g)
        self.W = QSpinBox()
        self.W.setRange(formats.W_MIN, formats.W_MAX)
        self.W.setValue(18)
        self.W.setSuffix(" bits")
        self.W.setKeyboardTracking(False)
        self.W.setToolTip("Controller word length W (plant stays 32 bits)")
        self.W.valueChanged.connect(self.word_length_changed)
        self.mode = QComboBox()
        self.mode.addItem("Round to nearest", "nearest")
        self.mode.addItem("Truncate", "trunc")
        self.mode.setToolTip("Rounding inside the controller (and the plant-to-controller "
                             "conversion)")
        self.mode.currentIndexChanged.connect(lambda i: self.mode_changed.emit(self.mode.itemData(i)))
        self.pmode = QComboBox()
        self.pmode.addItem("Round to nearest", "nearest")
        self.pmode.addItem("Truncate", "trunc")
        self.pmode.setToolTip("Rounding inside the simulated plant, independent of the "
                              "controller's")
        self.pmode.currentIndexChanged.connect(
            lambda i: self.pmode_changed.emit(self.pmode.itemData(i)))
        self.plant = QComboBox()
        self.plant.addItem("Linear")
        self.plant.addItem("Nonlinear (not in the HMI)")
        self.plant.model().item(1).setEnabled(False)
        form.addRow("Word length", self.W)
        form.addRow("Controller rounding", self.mode)
        form.addRow("Plant rounding", self.pmode)
        form.addRow("Plant", self.plant)
        self.fmt_label = QLabel("")
        self.fmt_label.setFont(QFont("monospace", 9))
        self.fmt_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        form.addRow(self.fmt_label)
        lamps = QHBoxLayout()
        self.lamps = {}
        for bit, name, tip in FLAGS:
            lab = QLabel(name)
            lab.setAlignment(Qt.AlignCenter)
            lab.setToolTip(tip + " (sticky)")
            lab.setStyleSheet(LAMP_OFF)
            lamps.addWidget(lab)
            self.lamps[bit] = lab
        clr = QPushButton("Clear")
        clr.setToolTip("Clear the sticky saturation flags")
        clr.clicked.connect(self.clear_flags_clicked)
        lamps.addWidget(clr)
        form.addRow(lamps)
        exp = QPushButton("Export CSV… (Ctrl+E)")
        exp.clicked.connect(self.export_clicked)
        form.addRow(exp)
        return g

    def add_section(self, w):
        """Insert a group box below the built-in ones (above the message line)."""
        lay = self.layout()
        lay.insertWidget(lay.indexOf(self.msg), w)

    # ----------------------------------------------------------------- slots
    def show_formats(self, f: formats.Formats, K_words):
        kmax = max(abs(v) for row in K_words for v in row)
        self.fmt_label.setText(
            f"state/ref  Q{f.W}.{f.FS}   gain  Q{f.W}.{f.FK}\n"
            f"thrust     Q{f.W}.{f.FU}   plant Q{f.WP}.{f.FP}\n"
            f"max |K word| {kmax} of {(1 << (f.W - 1)) - 1}")
        self.W.blockSignals(True)
        self.W.setValue(f.W)
        self.W.blockSignals(False)

    def show_flags(self, sticky: int):
        for bit, lab in self.lamps.items():
            lab.setStyleSheet(LAMP_ON if sticky & bit else LAMP_OFF)

    def show_message(self, text: str):
        self.msg.setText(text or "")

"""RTL panel: replay the recent flight through the Verilog and show the verdict."""
import time

from PySide6.QtCore import Signal
from PySide6.QtWidgets import (QComboBox, QFormLayout, QGroupBox, QLabel, QProgressBar,
                               QPushButton)

from hmi.rtl_replay import MUL_LAT_CHOICES, N_MAC_CHOICES

LENGTHS_S = (1.0, 2.0, 5.0, 10.0, 30.0)
OK_STYLE, BAD_STYLE = "color:#2a2;font-weight:bold", "color:#d33;font-weight:bold"


class RtlPanel(QGroupBox):
    run_requested = Signal(float, int, int)      # seconds, N_MAC, MUL_LAT
    cancel_requested = Signal()

    def __init__(self, parent=None):
        super().__init__("Hardware check (Verilog via cocotb)", parent)
        form = QFormLayout(self)
        self.length = QComboBox()
        for s in LENGTHS_S:
            self.length.addItem(f"last {s:g} s", s)
        self.length.setCurrentIndex(LENGTHS_S.index(5.0))
        self.length.setToolTip("How much of the current flight segment to replay "
                               "(Icarus runs about 450 ticks = 0.45 s of flight per second)")
        self.n_mac = QComboBox()
        for n in N_MAC_CHOICES:
            self.n_mac.addItem(str(n), n)
        self.n_mac.setCurrentIndex(N_MAC_CHOICES.index(2))
        self.n_mac.setToolTip("Multiply-accumulate units in lqr_core (area vs latency; 6 and 12 add a "
                              "registered adder tree); results must be identical for every choice")
        self.mul_lat = QComboBox()
        for n in MUL_LAT_CHOICES:
            self.mul_lat.addItem(str(n), n)
        self.mul_lat.setToolTip("Multiplier pipeline registers (the timing fallback build uses 2)")
        self.button = QPushButton("Run in RTL")
        self.button.setToolTip("Pause, replay the recent flight through lqr_system (the real "
                               "Verilog) and overlay the result on the plots")
        self.button.clicked.connect(self._clicked)
        self.progress = QProgressBar()
        self.progress.setTextVisible(True)
        self.progress.setValue(0)
        self.verdict = QLabel("not run yet")
        self.verdict.setWordWrap(True)
        form.addRow("Replay", self.length)
        form.addRow("N_MAC", self.n_mac)
        form.addRow("Multiplier latency", self.mul_lat)
        form.addRow(self.button)
        form.addRow(self.progress)
        form.addRow(self.verdict)
        self._running = False
        self._started = 0.0

    CANCEL_GUARD_S = 0.5          # a double-click on Run must not cancel the new run

    def _clicked(self):
        if self._running:
            if time.monotonic() - self._started >= self.CANCEL_GUARD_S:
                self.cancel_requested.emit()
        else:
            self.run_requested.emit(self.length.currentData(), self.n_mac.currentData(),
                                    self.mul_lat.currentData())

    def set_running(self, on: bool):
        self._running = bool(on)
        self._started = time.monotonic()
        self.button.setText("Cancel" if on else "Run in RTL")
        for w in (self.length, self.n_mac, self.mul_lat):
            w.setEnabled(not on)
        if on:
            self.progress.setValue(0)
            self.verdict.setStyleSheet("")
            self.verdict.setText("building and simulating…")

    def set_progress(self, k: int, n: int):
        self.progress.setMaximum(max(n, 1))
        self.progress.setValue(k)

    def show_verdict(self, ok: bool, text: str):
        self.verdict.setStyleSheet(OK_STYLE if ok else BAD_STYLE)
        self.verdict.setText(text)

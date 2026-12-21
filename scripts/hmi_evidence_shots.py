#!/usr/bin/env python
"""Screenshots of the real HMI window for the verification report (headless Qt).

    QT_QPA_PLATFORM=offscreen python scripts/hmi_evidence_shots.py OUT_DIR

hmi_rtl_trunc.png   W = 12, truncation in controller and plant: a step to (1.0, 0.8) m and a
                    thrust kick flown on the twin, then the last 5 s replayed through the
                    Verilog with N_MAC = 12, MUL_LAT = 2 (Run in RTL). Prints the verdict.
hmi_refused.png     A retune the HMI must refuse (position weight x100, R x0.01: linearly
                    stable, but it diverges once the thrust clamp is active). Prints the
                    message shown.
Exits non-zero if the replay is not bit-exact or the retune is not refused.
"""
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from PySide6.QtWidgets import QApplication  # noqa: E402

from hmi.app import MainWindow  # noqa: E402
from hmi.engine import Tuning  # noqa: E402


def _wait_rtl(win, app, timeout_s=600):
    t0 = time.time()
    while win.rtl_process is not None:
        app.processEvents()
        time.sleep(0.02)
        if time.time() - t0 > timeout_s:
            raise TimeoutError("RTL replay did not finish")
    app.processEvents()


def main(out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    app = QApplication.instance() or QApplication([])
    ok = True

    win = MainWindow()
    win.resize(1500, 950)
    win.show()
    app.processEvents()
    c = win.controls                    # drive the widgets, as a user would
    c.run_btn.setChecked(False)         # paused: the script steps the engine itself
    c.W.setValue(12)
    c.mode.setCurrentIndex(c.mode.findData("trunc"))
    c.pmode.setCurrentIndex(c.pmode.findData("trunc"))
    app.processEvents()
    win.set_target(1.0, 0.8)
    win.engine.step(3000)
    win.kick(0.2, -0.2)
    win.engine.step(3000)
    win.redraw()
    p = win.rtl_panel
    p.length.setCurrentIndex(p.length.findData(5.0))
    p.n_mac.setCurrentIndex(p.n_mac.findData(12))
    p.mul_lat.setCurrentIndex(p.mul_lat.findData(2))
    p.button.click()
    app.processEvents()
    _wait_rtl(win, app)
    text = win.rtl_panel.verdict.text()
    print("RTL verdict:", text)
    f = win.engine.fmt
    print("Engine formats:", f)
    ok &= text.startswith("bit-exact") and (f.W, f.mode, f.pmode) == (12, "trunc", "trunc")
    win.redraw()
    app.processEvents()
    win.grab().save(str(out / "hmi_rtl_trunc.png"))
    win.close()

    win = MainWindow()
    win.resize(1500, 1150)              # tall enough to show the message line at the bottom
    win.show()
    app.processEvents()
    win.controls.run_btn.setChecked(False)
    win.set_target(0.5, 0.5)
    win.engine.step(3000)
    K_before = [list(r) for r in win.engine.consts.K]
    win.controls.set_tuning(Tuning(q_pos=100.0, r=0.01))
    win.controls._emit_tuning()          # what releasing the slider does
    app.processEvents()
    msg = win.engine.last_error or ""
    print("Retune message:", msg)
    refused = [list(r) for r in win.engine.consts.K] == K_before and bool(msg)
    print("Gains unchanged after refusal:", refused)
    ok &= refused
    win.redraw()
    app.processEvents()
    win.grab().save(str(out / "hmi_refused.png"))
    win.close()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1] if len(sys.argv) > 1 else "docs/verification/img"))

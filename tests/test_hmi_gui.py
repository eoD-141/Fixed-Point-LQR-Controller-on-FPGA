"""HMI widgets and main window, headless (Plan 2, Tasks 3-4)."""
import gc
import os

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

import pyqtgraph as pg                                  # noqa: E402
from PySide6.QtCore import QPoint, QPointF, Qt          # noqa: E402
from PySide6.QtTest import QTest                         # noqa: E402
from PySide6.QtWidgets import QApplication               # noqa: E402

from hmi.engine import ARENA, TUNE_MAX, TUNE_MIN, Engine, Tuning   # noqa: E402
from model import formats, params                        # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture(autouse=True)
def close_plots(app):
    """Empty every plot a test made, while Qt and Python are both fully alive.

    PySide6 deletes the widgets that are left when Python exits one by one, in no useful order. A
    plot item deleted that way can call back into Python code that is already gone: the tests
    passed, then the process often died (segmentation fault, 0xC0000005 on Windows)."""
    yield
    for w in app.allWidgets():
        if isinstance(w, pg.PlotWidget) and w.plotItem is not None:
            w.close()
        elif isinstance(w, pg.GraphicsLayoutWidget) and not w.closed:
            for item in list(w.ci.items):
                item.close()
            w.close()
    gc.collect()


def test_drone_view_click_emits_target(app):
    from hmi.drone_view import DroneView
    v = DroneView(ARENA)
    v.resize(600, 500)
    v.show()
    QTest.qWaitForWindowExposed(v)
    app.processEvents()
    got = []
    v.target_clicked.connect(lambda a, b: got.append((a, b)))
    sp = v.getPlotItem().vb.mapViewToScene(QPointF(0.5, 1.0))
    wp = v.mapFromScene(sp)
    QTest.mouseClick(v.viewport(), Qt.RightButton, Qt.NoModifier, QPoint(wp.x(), wp.y()))
    app.processEvents()
    assert got == []                               # right click does not move the target
    QTest.mouseClick(v.viewport(), Qt.LeftButton, Qt.NoModifier, QPoint(wp.x(), wp.y()))
    app.processEvents()
    assert len(got) == 1
    assert got[0][0] == pytest.approx(0.5, abs=0.02) and got[0][1] == pytest.approx(1.0, abs=0.02)
    v.close()


def test_drone_view_draws(app):
    from hmi.drone_view import DroneView
    v = DroneView(ARENA)
    v.update_view([0.2, 0.3, 0.1, 0, 0, 0], [1, 1, 0, 0, 0, 0], [0.1, 0.2],
                  params.PARAMS["F_max"], trail=([0, 0.2], [0, 0.3]),
                  x_float=[0.2, 0.3, 0.1, 0, 0, 0])
    xs, ys = v.body.getData()
    assert xs[0] < 0.2 < xs[1] and ys[0] < 0.3 < ys[1]     # +theta: right end higher


def test_plots_accept_history(app):
    from hmi.plots import LivePlots
    e = Engine()
    e.set_setpoint(0.5, 0.5)
    e.step(1500)
    p = LivePlots(params.PARAMS["F_max"])
    p.update_plots(e.history.arrays())
    x = p.c["px"].xData
    assert len(x) == 1500
    e.step(12000)
    p.update_plots(e.history.arrays())
    t = p.c["px"].xData
    assert 9.99 <= t[-1] - t[0] <= 10.0 + 1e-9 and len(t) <= 2 * 2500
    p.set_overlay(None)
    assert "RTL" not in [lab.text for _, lab in p.p_pos.legend.items]
    a = e.history.arrays(last=100)
    assert len(a["t"]) == 100 and a["t"][-1] == pytest.approx(13.499)
    p.set_overlay(a)
    assert "RTL" in [lab.text for _, lab in p.p_pos.legend.items]
    p.set_overlay(None)
    assert "RTL" not in [lab.text for _, lab in p.p_pos.legend.items]


def test_slider_mapping_log(app):
    from hmi.controls import SLIDER_STEPS, mult_to_slider, slider_to_mult
    assert slider_to_mult(SLIDER_STEPS // 2) == pytest.approx(1.0, rel=1e-9)
    assert slider_to_mult(0) == pytest.approx(TUNE_MIN, rel=1e-9)
    assert slider_to_mult(SLIDER_STEPS) == pytest.approx(TUNE_MAX, rel=1e-9)
    assert mult_to_slider(1.0) == SLIDER_STEPS // 2


def test_control_panel_signals(app):
    from hmi.controls import ControlPanel
    c = ControlPanel()
    got = {}
    c.kick.connect(lambda a, b: got.setdefault("kick", (a, b)))
    c.tuning_changed.connect(lambda t: got.setdefault("tune", t))
    c.word_length_changed.connect(lambda w: got.setdefault("W", w))
    c.kick_buttons["Push right"].click()
    assert got["kick"] == pytest.approx((-0.2, 0.2))
    for v in (110, 130, 150):                      # keyboard steps: debounced to one retune
        c.sliders["r"].setValue(v)
    assert "tune" not in got
    QTest.qWait(400)
    assert got["tune"] == Tuning(r=pytest.approx(10.0))
    c.W.setValue(12)
    assert got["W"] == 12


def test_format_readout(app):
    from hmi.controls import ControlPanel
    c = ControlPanel()
    f = formats.choose(12)
    c.show_formats(f, [[1, -5], [3, 2]])
    assert "gain  Q12.11" in c.fmt_label.text()
    assert c.W.value() == 12


@pytest.fixture
def win(app):
    from hmi.app import MainWindow
    w = MainWindow()
    w.timer.stop()                       # tests drive advance() themselves
    yield w
    w.close()


def test_main_window_runs(win):
    win.advance(0.05)
    assert win.engine.tick == 50
    win.controls.speed.setCurrentIndex(4)            # 4x
    win.advance(0.1)
    assert win.engine.tick == 450                    # 4x keeps real time up to MAX_DT_S
    win.advance(0.5)
    assert win.engine.tick == 850                    # capped per frame
    win.controls.run_btn.setChecked(False)
    win.advance(0.5)
    assert win.engine.tick == 850 and "paused" in win.status.text()


def test_click_sets_setpoint_and_flies(win):
    win.view.target_clicked.emit(1.0, 0.5)
    assert [s.value() for s in win.controls.sp] == [1.0, 0.5]
    for _ in range(40):
        win.advance(0.1)                 # 4 s
    x = win.engine.x_phys
    assert abs(x[0] - 1.0) < 0.05 and abs(x[1] - 0.5) < 0.05


def test_word_length_control_updates_readout(win):
    win.controls.W.setValue(10)
    win.advance(0.03)
    assert win.engine.fmt.W == 10 and "W=10" in win.status.text()
    assert "Q10." in win.controls.fmt_label.text()


def test_plant_rounding_control(win):
    """The Plant rounding box changes only the plant's rounding (new segment) and the status
    bar names both modes once they differ."""
    win.advance(0.03)
    win.controls.pmode.setCurrentIndex(win.controls.pmode.findData("trunc"))
    win.advance(0.03)
    assert (win.engine.fmt.mode, win.engine.fmt.pmode) == ("nearest", "trunc")
    assert len(win.engine.segments) == 2
    assert "ctrl nearest / plant trunc" in win.status.text()
    assert "new segment" in win.controls.msg.text()
    win.controls.mode.setCurrentIndex(win.controls.mode.findData("trunc"))
    win.advance(0.03)
    assert (win.engine.fmt.mode, win.engine.fmt.pmode) == ("trunc", "trunc")
    assert "W=18 trunc " in win.status.text()


def test_rejected_tuning_shows_message(win):
    win.controls.tuning_changed.emit(Tuning(q_pos=100, r=0.01))
    assert win.engine.last_error and win.engine.last_error in win.controls.msg.text()
    assert win.controls.tuning() == Tuning(q_pos=pytest.approx(1.0), q_ang=pytest.approx(1.0),
                                           q_vel=pytest.approx(1.0), q_rate=pytest.approx(1.0),
                                           r=pytest.approx(1.0))


def test_shortcut_kick_and_nudge(win, app):
    win.show()
    QTest.qWaitForWindowExposed(win)
    win.activateWindow()
    win.view.setFocus()
    app.processEvents()
    QTest.keyClick(win.view, Qt.Key_Right)
    assert win.engine.x_ref_phys[0] == pytest.approx(0.1)
    QTest.keyClick(win.view, Qt.Key_D)
    assert win.engine._dist                # kick queued
    QTest.keyClick(win.view, Qt.Key_Space)
    assert not win.running


def test_keys_stay_with_focused_widgets(win, app):
    """Arrow keys in a spin box or on a slider edit that widget; they do not move the target."""
    win.show()
    QTest.qWaitForWindowExposed(win)
    win.activateWindow()
    c = win.controls
    c.sp[1].setFocus()
    app.processEvents()
    QTest.keyClick(c.sp[1], Qt.Key_Up)
    assert c.sp[1].value() == pytest.approx(0.1)
    s = c.sliders["q_pos"]
    s.setFocus()
    app.processEvents()
    QTest.keyClick(s, Qt.Key_Right)
    assert s.value() == 101
    assert win.engine.x_ref_phys[0] == 0.0
    assert all(b.focusPolicy() == Qt.NoFocus for b in c.kick_buttons.values())


def test_screenshot(win, tmp_path):
    win.resize(1500, 850)                 # the default size is clamped to the (offscreen) screen
    win.view.target_clicked.emit(1.0, 0.5)
    for _ in range(20):
        win.advance(0.1)
    win.controls.kick_buttons["Push left"].click()
    win.advance(0.01)
    img = win.grab()
    assert img.save(str(tmp_path / "hmi.png"))
    assert img.width() >= 1200 and img.height() >= 700


needs_iverilog = pytest.mark.skipif(__import__("shutil").which("iverilog") is None,
                                    reason="Icarus Verilog not installed")


def test_rtl_panel_signals(app):
    from hmi.rtl_panel import RtlPanel
    p = RtlPanel()
    got = []
    p.run_requested.connect(lambda *a: got.append(("run",) + a))
    p.cancel_requested.connect(lambda: got.append(("cancel",)))
    p.button.click()
    assert got == [("run", 5.0, 2, 0)]
    assert [p.n_mac.itemData(i) for i in range(p.n_mac.count())] == [1, 2, 3, 6, 12]
    p.set_running(True)
    assert p.button.text() == "Cancel" and not p.n_mac.isEnabled()
    p.button.click()
    assert got[-1] == ("run", 5.0, 2, 0)          # double-click guard: no cancel yet
    p._started -= 1.0
    p.button.click()
    assert got[-1] == ("cancel",)
    p.set_running(False)
    assert p.button.text() == "Run in RTL"


def _wait_rtl(win, app, ms=180000):
    p = win.rtl_process
    if p is not None:
        p.waitForFinished(ms)
    for _ in range(20):
        app.processEvents()
        if win.rtl_process is None:
            break
        QTest.qWait(50)
    assert win.rtl_process is None


@needs_iverilog
def test_run_rtl_end_to_end(win, app):
    win.view.target_clicked.emit(0.5, 0.3)
    for _ in range(4):
        win.advance(0.1)
    assert win.engine.tick == 400
    win.run_rtl(0.3, 2, 0)
    assert not win.running
    _wait_rtl(win, app)
    text = win.rtl_panel.verdict.text()
    assert text.startswith("bit-exact: 300 of 300"), text
    ov = win.plots._overlay
    assert len(ov["t"]) == 300 and ov["t"][-1] == pytest.approx(400 * 0.001)
    assert win.rtl_panel.progress.value() == 300


@needs_iverilog
def test_reset_during_job_discards_overlay(win, app):
    win.advance(0.1)
    win.run_rtl(1.0, 2, 0)
    win.reset()
    _wait_rtl(win, app)
    assert win.plots._overlay is None
    assert "discarded" in win.rtl_panel.verdict.text()


def test_run_rtl_empty_segment(win):
    win.reset()
    win.run_rtl(5.0, 2, 0)
    assert win.rtl_process is None
    assert "nothing to replay" in win.rtl_panel.verdict.text()


@needs_iverilog
def test_cancel_stops_simulator(win, app):
    import subprocess
    win.advance(0.1)
    for _ in range(30):
        win.engine.step(1000)                       # 30 s of flight
    win.run_rtl(30.0, 2, 0)
    QTest.qWait(2500)                               # let the build start the simulator
    pid = win.rtl_process.processId()
    win.cancel_rtl()
    _wait_rtl(win, app)
    assert "cancelled" in win.rtl_panel.verdict.text()
    for _ in range(30):                             # SIGKILLed children are reaped shortly
        left = subprocess.run(["pgrep", "-g", str(pid)], capture_output=True, text=True).stdout
        if not left.strip():
            break
        QTest.qWait(100)
    assert left.strip() == "", f"processes left in the job's group: {left}"

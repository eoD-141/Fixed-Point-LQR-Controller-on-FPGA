# HMI Live Mode Implementation Plan (Plan 2 of 4)

> **Status: completed and merged to `main`.** Kept as the record of how the work was planned: the step boxes were not ticked, and branch instructions no longer apply.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A Python desktop HMI that flies the simulated planar quadrotor live on the bit-exact twin: animated drone with click-to-set target, live state/thrust/error plots, disturbance kicks, Q/R retuning with formats that follow the new gains, word-length and rounding selectors, and CSV export.

**Architecture:** A Qt-free `hmi/engine.py` owns the simulation: it runs `model.twin` (fixed point) and a float reference side by side and records every run as *segments* (constant formats, initial state, per-tick events), which Plan 3 replays through the Verilog. `model/formats.py` gains an optional `K` argument so formats are chosen from the gains actually in use. A PySide6 + pyqtgraph window (`hmi/app.py` plus three widgets) drives the engine from a timer.

**Tech Stack:** Python 3.10+, numpy, python-control (existing); PySide6 and pyqtgraph (new, in `requirements-hmi.txt`); pytest. Runs in WSL (WSLg displays the window); tests run headless with `QT_QPA_PLATFORM=offscreen`.

**Spec:** `docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md` (sections 1, 2 anti-goals, 6.1, 7)

**Scope:** Design stage 5 (HMI live mode). Plan 3 adds "Run in RTL". Plant selector shows "linear" only; the nonlinear plant arrives with Plan 4 (a parallel branch also editing `model/` and `sim/`, so changes there stay minimal: only Task 1 touches `model/`).

## Global Constraints

- Twin arithmetic is the contract: the HMI never re-implements fixed-point math; it calls `model.twin.ctrl_step`, `plant_step`, `plant_to_ctrl` and `make_consts`.
- Word length W selectable 8–24 (`formats.W_MIN..W_MAX`); WP fixed at 32; rounding `"nearest"` or `"trunc"`.
- Ts = 1 ms (`params.PARAMS["Ts"]`); real-time speed means 1000 ticks per wall-clock second.
- Q/R come from Bryson's rule defaults (`params.Q_DEFAULT`, `params.R_DEFAULT`) times user multipliers; K from `model.gains.design`.
- Formats are a pure function of (W, WP, mode, K). A change of formats starts a new segment; within a segment the formats never change (that is what one RTL build can replay).
- An infeasible retune (no consistent formats, unstable closed loop, or `dlqr` failure) is rejected with a message and the previous tuning stays active.
- `pytest tests sim` must still pass without PySide6 installed: GUI tests use `pytest.importorskip("PySide6")`.
- No Qt imports in `hmi/engine.py`.

## Review Focus

1. **Aggressive retune** (R ×0.01) → K grows past the default gain format; formats adapt (FK drops), the K words fit, no `ValueError` from `make_consts`. A retune that is linearly stable but diverges once the thrust clamp is active (found during Task 2: position Q ×100 with R ×0.01) is rejected with that reason. Test: `test_choose_with_large_K`, `test_K_diverging_under_clamp` (Task 1), `test_retune_changes_formats_starts_segment`, `test_retune_diverging_under_clamp_rejected` (Task 2).
2. **Setpoint outside the representable range** (click far outside the arena, W=8) → clamped to the arena and to what the state format can hold, never a crash. Test: `test_setpoint_clamped` (Task 2).
3. **Word-length change mid-flight** → drone continues from its current physical state (requantized), plots continue, a new segment starts. Test: `test_word_length_change_keeps_state` (Task 2).
4. **Kick while a kick is still active, or kicks big enough to saturate** → disturbances add up per tick, are clamped to the thrust format, and the loop stays stable. Test: `test_overlapping_kicks` (Task 2).
5. **Long sessions** (minutes at 4×) → memory bounded for plots (ring buffer), segment log grows linearly but export still works. Test: `test_history_ring_buffer` (Task 2).

---

## File Structure

```
model/formats.py           + optional K argument to choose(); range analysis keyed by K
hmi/__init__.py
hmi/__main__.py            python -m hmi
hmi/engine.py              Tuning, Segment, Engine (Qt-free)
hmi/drone_view.py          DroneView: arena, drone, target; click-to-set
hmi/plots.py               LivePlots: position, angle, thrust, fixed-vs-float error
hmi/controls.py            ControlPanel: run/pause/reset/speed, setpoint, kicks, Q/R, W, rounding, export
hmi/app.py                 MainWindow wiring + QTimer loop + shortcuts
requirements-hmi.txt       PySide6, pyqtgraph
tests/test_formats_k.py    Task 1
tests/test_hmi_engine.py   Task 2
tests/test_hmi_gui.py      Tasks 3-4 (offscreen)
docs/hmi.md                user guide (Task 4)
```

---

### Task 1: Formats follow the gains (K-aware range analysis)

**Files:** Modify `model/formats.py`; Test `tests/test_formats_k.py`

**Interfaces — Produces:**
- `formats.choose(W, WP=32, mode="nearest", K=None) -> Formats`. `K=None` keeps today's result exactly. With `K` (2×6 array-like), the range analysis (state, thrust and gain maxima over `RANGE_SCENARIOS`) is rerun with that K.
- `formats.range_maxima(K=None) -> dict` (same keys as now).

- [ ] **Step 1: Write failing tests**
  - `test_choose_default_unchanged`: `choose(18) == choose(18, K=default_model()[2])` and equals `Formats(W=18, FS=13, FK=17, FU=16, WP=32, FP=27, FA=30, FB=30)`.
  - `test_choose_with_large_K`: `K4 = 4 * K0`; `f = choose(18, K=K4)`; `f.FK == 15`; `make_consts(f, Ad, Bd, K4, PARAMS)` does not raise; every `|K word| <= 2**17 - 1`.
  - `test_choose_with_small_K`: `choose(18, K=K0 / 8).FK == 20`.
  - `test_retuned_dlqr_gains_fit` (parametrized W in 8, 12, 18, 24 and multipliers (100, 1), (1, 0.01), (0.01, 100)): `K = gains.design(Ad, Bd, Q_DEFAULT*a, R_DEFAULT*b)`; `make_consts(choose(W, K=K), ...)` does not raise.
  - `test_range_maxima_cached`: two calls with equal K return equal dicts; the second call is at least 10× faster.
- [ ] **Step 2:** Run `python -m pytest tests/test_formats_k.py -v`; expect failures (unexpected keyword `K`).
- [ ] **Step 3: Implement.** `_range_maxima(key)` keeps its `lru_cache` (raise `maxsize` to 64); `key` is `None` or a tuple of the 12 K floats; `range_maxima(K)` and `choose(..., K)` build the key with `tuple(float(v) for v in np.ravel(K))`. Nothing else in the module changes.
- [ ] **Step 4:** Run `python -m pytest tests -q`; all pass (including the unchanged generator check `python scripts/check_generated.py`).
- [ ] **Step 5: Commit** `feat(model): formats.choose accepts K so formats follow retuned gains`

---

### Task 2: Simulation engine

**Files:** Create `hmi/__init__.py`, `hmi/engine.py`; Test `tests/test_hmi_engine.py`

**Interfaces — Consumes:** Task 1 `choose(..., K=)`; `twin.make_consts/plant_to_ctrl/ctrl_step/plant_step`; `gains.design`; `plant.continuous/discretize`.

**Interfaces — Produces:**
- `Tuning(q_pos=1.0, q_ang=1.0, q_vel=1.0, q_rate=1.0, r=1.0)` frozen dataclass; `.Q() -> ndarray(6,6)` multiplies `Q_DEFAULT` diag entries (px,pz)·q_pos, θ·q_ang, (vx,vz)·q_vel, ω·q_rate; `.R()` = `R_DEFAULT·r`. Allowed multiplier range `TUNE_MIN=0.01 .. TUNE_MAX=100`.
- `Segment` dataclass: `fmt: Formats`, `consts: Consts` (at segment start), `x0_p: list[int]`, `start_tick: int`, `events: dict[int, dict]` with optional keys `"x_ref"` (6 ints, (W,FS)), `"K"` (2×6 ints), `"dist"` (2 ints, (W,FU)), keyed by tick offset within the segment, `n_ticks: int`, and recorded `x_p`, `u`, `flags` lists (one entry per tick, same meaning as `twin.run_loop`).
- `Engine(W=18, mode="nearest", tuning=Tuning())`, attributes/properties: `fmt`, `consts`, `K_float`, `tuning`, `tick`, `segments: list[Segment]`, `segment` (current), `x_ref_phys: ndarray(6)`, `history` (ring buffer, `HISTORY=20000` ticks), `last_error: str | None`.
  - `step(n: int) -> None` advances n ticks (twin + float reference).
  - `set_setpoint(px: float, pz: float) -> tuple[float, float]` clamps to `ARENA` (`px ∈ [-2, 2]`, `pz ∈ [-1, 2]` m) and to the state format's range / `HEADROOM`, returns the value used. Takes effect from the next tick (event `x_ref`).
  - `kick(d1: float, d2: float, ticks: int = 20)` adds `[d1, d2]` N to each of the next `ticks` ticks (overlapping kicks add; each tick's sum saturates to the thrust format).
  - `set_tuning(t: Tuning) -> bool` returns False and sets `last_error` when rejected; when formats are unchanged it logs a `"K"` event in the current segment, otherwise starts a new segment.
  - `set_word_length(W: int)`, `set_mode(mode: str)` start a new segment from the current physical state.
  - `reset()` clears the state to hover at the origin, reference 0, new segment; keeps W, mode, tuning.
  - `history.arrays() -> dict` of numpy arrays: `t` (s), `x` (n×6 physical, twin), `x_float` (n×6), `x_ref` (n×6), `u` (n×2, N), `d` (n×2, N), `flags` (n,).
  - `export_csv(path)` writes all segments' ticks: `tick,t,seg,px,pz,theta,vx,vz,omega,px_ref,pz_ref,F1,F2,d1,d2,flags,px_float,pz_float,theta_float,vx_float,vz_float,omega_float`, plus a `#` header line with the formats of each segment.
- Float reference: `u = clip(u_ff - K_float(x - x_ref), 0, F_max)`, plant `x' = Ad x + Bd (u - u_ff + d)` in float64 with the same events; at every new segment it restarts from the twin's physical state.

- [ ] **Step 1: Write failing tests** (all in `tests/test_hmi_engine.py`)
  - `test_hover_stays_at_origin`: `e = Engine(); e.step(200)`; twin state all zero, `u == u_hover` every tick, flags all 0.
  - `test_matches_run_loop`: `e.set_setpoint(1.0, 0.0); e.step(300)`; equals `twin.run_loop(x0, x_ref_ints, 300, c, f)` on `x_p`, `u`, `flags` exactly (the engine is a re-sequencing of the twin, not a new model).
  - `test_float_reference_close`: after a 1 m x step and 3000 ticks at W=18, `max |x - x_float|` over position < 1e-3 m.
  - `test_kick_and_overlapping_kicks`: `kick(0.1,-0.1,20)` then after 10 ticks `kick(0.1,-0.1,20)`: ticks 10–19 carry 0.2 N (as thrust words); events in the segment match; flags stay free of `FLAG_PLANT_SAT`; state returns to within 1 mm of origin after 3000 ticks.
  - `test_setpoint_clamped`: `set_setpoint(50, -50)` returns `(2.0, -1.0)`; at W=8 the returned px also satisfies `|px| * 2**FS <= (2**7-1)/HEADROOM`.
  - `test_retune_same_formats_logs_K_event`: `set_tuning(Tuning(q_pos=1.5))` keeps one segment and adds a `"K"` event equal to the new K words.
  - `test_retune_changes_formats_starts_segment`: `set_tuning(Tuning(q_pos=100, r=0.01))` returns True; new segment with smaller FK; `x0_p` equals the previous segment's last plant state (same WP/FP, so identical ints).
  - `test_retune_rejected`: `set_tuning(Tuning(r=1e-6))` (outside range) returns False, `last_error` non-empty, tuning unchanged.
  - `test_word_length_change_keeps_state`: fly a 1 m x step for 500 ticks, `set_word_length(10)`; new segment `fmt.W == 10`; physical state before and after differs by < 1 LSB of FP; flight continues to the target (within 5 cm after 5000 more ticks).
  - `test_history_ring_buffer`: 25000 ticks → `len(history.arrays()["t"]) == 20000`, last t == 25.0 - 0.001 is the newest sample.
  - `test_export_csv`: `export_csv(tmp_path/"run.csv")`; rows = total ticks; header columns exactly as listed; parseable with `numpy.loadtxt(delimiter=",", comments="#", skiprows=…)`.
- [ ] **Step 2:** Run `python -m pytest tests/test_hmi_engine.py -v`; expect ImportError.
- [ ] **Step 3: Implement** `hmi/engine.py` per the interfaces. Per tick, in this order: apply the event of this tick (if any) to the active x_ref/K, convert dist to thrust words, then `x_c = plant_to_ctrl`, `ctrl_step`, `plant_step` (identical to `twin.run_loop`), record, advance the float reference. Event semantics match the RTL's COMMIT-at-tick-boundary and one-tick DIST (docs/register_map.md), so Plan 3 can replay them through the bus.
- [ ] **Step 4:** Run `python -m pytest tests -q`; all pass.
- [ ] **Step 5: Commit** `feat(hmi): Qt-free simulation engine on the bit-exact twin`

---

### Task 3: Widgets (drone view, live plots, control panel)

**Files:** Create `hmi/drone_view.py`, `hmi/plots.py`, `hmi/controls.py`, `requirements-hmi.txt`; Test `tests/test_hmi_gui.py`

**Interfaces — Consumes:** Task 2 `Engine`, `Tuning`, `ARENA`, `history.arrays()`.

**Interfaces — Produces:**
- `DroneView(QWidget)`: `update_view(x: ndarray(6), x_ref: ndarray(6), u: ndarray(2), F_max: float)`; signal `target_clicked(float, float)` (metres, clamped to `ARENA` by the engine). Draws arena grid in metres, the drone as a body bar of half-length L scaled ×4 for visibility (scale stated in the legend) rotated by θ, two thrust arrows proportional to u/F_max, a ghost trail of the last 2 s, and the target marker.
- `LivePlots(QWidget)`: `update_plots(arrays: dict, window_s: float = 10.0)`; four stacked plots sharing the time axis: positions px, pz with dashed references; θ in degrees; F1, F2 with the 0 and F_max limits as dashed lines; |x − x_float| for px and pz on a log axis (“fixed − float error”). Plan 3 adds overlay curves through `set_overlay(arrays: dict | None)` (defined here, draws nothing until given data).
- `ControlPanel(QWidget)` signals: `run_toggled(bool)`, `reset_clicked()`, `speed_changed(float)` (0.25, 0.5, 1, 2, 4), `setpoint_changed(float, float)`, `kick(float, float)`, `tuning_changed(Tuning)`, `word_length_changed(int)`, `mode_changed(str)`, `export_clicked()`; slots `show_formats(fmt: Formats, K_words)`, `show_flags(sticky_flags: int)`, `show_message(str)`. Q/R sliders are logarithmic (TUNE_MIN..TUNE_MAX, 1.0 at the middle) and emit on release, with a "Defaults" button. Kick buttons: "Push left", "Push right" (differential ±strength), "Gust up", "Gust down" (common-mode ±strength); strength spin box 0.01–0.30 N, default 0.10. Plant selector "Linear" enabled, "Nonlinear (Plan 4)" disabled. Flag lamps for err sat, out sat, thrust clamp, plant sat, with tooltips.

- [ ] **Step 1: Write failing tests** (module-level `pytest.importorskip("PySide6")`, `QT_QPA_PLATFORM=offscreen` set in a fixture before `QApplication`):
  - `test_drone_view_click_emits_target`: map scene point (0.5, 1.0) to widget coordinates, send a mouse press; one `target_clicked` with values within 0.02 m.
  - `test_plots_accept_history`: engine stepped 1500 ticks; `update_plots(e.history.arrays())`; the px curve has 1500 points within the 10 s window.
  - `test_slider_mapping_log`: slider at the middle position emits multiplier 1.0; at the ends TUNE_MIN and TUNE_MAX (±1e-9 relative).
  - `test_format_readout`: `show_formats(choose(12), ...)` shows the text `Q12.11` for gains.
- [ ] **Step 2:** Run `python -m pytest tests/test_hmi_gui.py -v`; expect ImportError.
- [ ] **Step 3: Implement** with pyqtgraph `PlotWidget` for the drone view (so axes are in metres and `mapSceneToView` gives click coordinates) and `GraphicsLayoutWidget` for plots. Update only `setData` on existing items per frame (no item re-creation) so the frame stays under ~10 ms.
- [ ] **Step 4:** Run `python -m pytest tests -q`; all pass.
- [ ] **Step 5: Commit** `feat(hmi): drone view, live plots and control panel widgets`

---

### Task 4: Main window, run loop, docs and CI

**Files:** Create `hmi/app.py`, `hmi/__main__.py`, `docs/hmi.md`; Modify `README.md`, `.github/workflows/ci.yml`; Test `tests/test_hmi_gui.py`

**Interfaces — Consumes:** Tasks 2–3.

**Interfaces — Produces:** `MainWindow(engine: Engine | None = None)`; `MainWindow.advance(dt_s: float)` (steps `round(dt_s * speed * 1000)` ticks, capped at 200 per call, then redraws); `python -m hmi` opens the window. Layout per spec §7: left drone view, centre plots, right controls, status bar with tick, time, speed, segment count and formats. A `QTimer` at 30 Hz calls `advance` with the measured wall-clock interval. Shortcuts: Space run/pause, R reset, arrow keys move the target by 0.1 m, A/D push left/right, W/S gust up/down, Ctrl+E export.

- [ ] **Step 1: Write failing tests**
  - `test_main_window_runs`: `w = MainWindow(); w.advance(0.5)` with speed 1 → `engine.tick == 200` (cap) and after two more calls 600; no exception.
  - `test_click_sets_setpoint_and_flies`: emit `target_clicked(1.0, 0.5)`, advance 3 s of ticks in loops; drone within 5 cm of (1.0, 0.5).
  - `test_word_length_control_updates_readout`: set the W spin box to 10 → status bar shows `W=10` and `engine.fmt.W == 10`.
  - `test_rejected_tuning_shows_message`: emit an infeasible tuning → status/message area contains the engine's `last_error`.
  - `test_screenshot`: `w.grab().save(tmp_path/"hmi.png")` succeeds and the image is at least 1200×700.
- [ ] **Step 2:** Run; expect failures.
- [ ] **Step 3: Implement** `MainWindow`; `docs/hmi.md` (install `pip install -r requirements-hmi.txt`, WSLg note, every control and shortcut, what a segment is, what the error plot measures); README Status/Layout rows for `hmi/`; CI installs `libegl1 libxkbcommon0 libfontconfig1 libdbus-1-3`, `requirements-hmi.txt`, and sets `QT_QPA_PLATFORM=offscreen`.
- [ ] **Step 4:** Run `python -m pytest tests sim -q`; all pass. Save a screenshot to `docs/img/hmi_live.png` and link it from `docs/hmi.md`.
- [ ] **Step 5: Commit** `feat(hmi): main window and live loop; docs and CI`

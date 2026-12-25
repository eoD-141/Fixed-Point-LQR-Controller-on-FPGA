# HMI RTL Mode Implementation Plan (Plan 3 of 4)

> **Status: completed and merged to `main`.** Kept as the record of how the work was planned: the step boxes were not ticked, and branch instructions no longer apply.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A "Run in RTL" button in the HMI that replays the recent flight through the real Verilog (`lqr_system`) with cocotb and Icarus, overlays the RTL traces on the live plots, and flags any tick where the RTL differs from the twin.

**Architecture:** The live engine (Plan 2) records flights as segments with constant formats and per-tick events. `hmi/rtl_replay.py` cuts the last N seconds of the current segment into a self-contained *job* (formats, constants, start state, events), writes a per-job `lqr_params.vh` with `model.gen_params.render_vh`, builds `lqr_system` and runs the cocotb test `hmi/rtl_tb.py`, which drives the register bus exactly as a host would (XREF/K + COMMIT, DIST, STEP) and records state, thrusts and STATUS per tick. The HMI runs the job in a `QProcess` (`python -m hmi.rtl_replay JOB_DIR`), shows progress, then compares the result with `hmi.engine.replay_segment` bit for bit.

**Tech Stack:** cocotb ≥ 2.0 (`cocotb_tools.runner`), Icarus Verilog (default; `SIM` env var as in Plan 1), PySide6 `QProcess`, pyqtgraph.

**Spec:** `docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md` (§4 approach C, §7 "Run in RTL", anti-goal "HMI that silently disagrees with the hardware")

**Scope:** Design stage 6. Linear plant only (the nonlinear plant is Plan 4).

## Global Constraints

- The RTL is driven only through its host bus (docs/register_map.md) plus read-only taps already on `lqr_system` ports (`x_flat_o`, `status_o`, `tick_done`) and the internal `u_flat` net; no RTL file changes.
- Event semantics are the register map's: XREF and K writes go to shadows and take effect with COMMIT at the next tick boundary; DIST applies to exactly one tick; ticks are issued with CTRL.STEP.
- Pass = for every replayed tick, RTL plant state after the tick, thrusts and STATUS flags (bits 0–3, cleared after each tick) equal the twin's.
- Measured speed (Icarus, this container): about 450 ticks per second, so the HMI offers replay lengths 1, 2, 5, 10, 30 s (default 5 s, about 11 s of simulation plus a few seconds of build).
- Builds go to `build/hmi_rtl/` (git-ignored); each job is its own directory.
- `N_MAC` (1, 2, 3, 6; 12 added on 2026-12-18) and `MUL_LAT` (0, 1, 2) are selectable, defaults 2 and 0 (the RTL supports them; results must be bit-exact for all).
- No Qt imports in `hmi/rtl_replay.py` or `hmi/rtl_tb.py`.
- Without Icarus or cocotb the button reports the missing tool instead of failing silently; tests that need Icarus skip when `iverilog` is not on PATH.

## Review Focus

1. **Replay window starts mid-segment** (the last 5 s of a 60 s flight): the job must start from the recorded state, reference and gains active at that tick, not from the segment start. Test: `test_slice_mid_segment_replays_exactly` (Task 1).
2. **K retune event inside the window** (formats unchanged) → K shadow writes + COMMIT before that tick; RTL stays bit-exact. Test: `test_rtl_matches_twin_with_events` (Task 1).
3. **Kicks and saturation inside the window** (clamp active, DIST on consecutive ticks) → STATUS per tick matches the twin's flags. Same test.
4. **User keeps flying, changes W, or resets while the RTL job runs** → the job keeps its own copy of the segment; the result overlays at the right times or is discarded if the engine was reset; the UI never blocks. Test: `test_reset_during_job_discards_overlay` (Task 2).
5. **A mismatch** (simulated by corrupting one RTL value) → shown in red with the first tick and field, not hidden. Test: `test_compare_reports_first_mismatch` (Task 1).

---

## File Structure

```
hmi/rtl_replay.py     slice_segment, Job, write_job, run_job (cocotb runner), compare, to_physical, CLI
hmi/rtl_tb.py         cocotb test: drive lqr_system through the bus from job.json, write result.json
hmi/rtl_panel.py      RtlPanel widget: length, N_MAC, MUL_LAT, Run in RTL, progress, verdict
hmi/app.py            wire RtlPanel: QProcess, pause, overlay
tests/test_rtl_replay.py
tests/test_hmi_gui.py (RTL panel tests)
docs/hmi.md, README.md, .gitignore
```

---

### Task 1: Replay jobs through the Verilog

**Files:** Create `hmi/rtl_replay.py`, `hmi/rtl_tb.py`; Modify `.gitignore` (`build/`); Test `tests/test_rtl_replay.py`

**Interfaces — Consumes:** `hmi.engine.Segment`, `replay_segment`; `model.gen_params.render_vh(fmt, consts)`; `sim/conftest.py` source list conventions (`SRC` of `sim/test_lqr_system.py`).

**Interfaces — Produces:**
- `slice_segment(seg: Segment, start: int, n: int) -> Segment` — a segment whose tick 0 is `seg`'s tick `start`: `x0_p = seg.x_p[start]`, `x_ref0` and `consts.K` = the reference and gains in use at tick `start` (an event at `start` is kept at offset 0; re-applying it is harmless), events shifted by `-start`, recorded lists sliced, `start_tick = seg.start_tick + start`.
- `last_window(seg: Segment, seconds: float) -> Segment` — `slice_segment` of the last `min(n_ticks, round(seconds / Ts))` ticks.
- `write_job(seg: Segment, job_dir: Path, n_mac=2, mul_lat=0) -> Path` — writes `job.json` (`formats`, `consts`, `x0_p`, `x_ref0`, `events` with string keys, `n_ticks`, `start_tick`, `n_mac`, `mul_lat`) and `lqr_params.vh` (`render_vh(seg.fmt, seg.consts)`).
- `run_job(job_dir: Path, sim: str = os.getenv("SIM", "icarus")) -> dict` — builds `lqr_system` (W/N_MAC/MUL_LAT parameters, `DIV=50000`, include `job_dir` before `rtl/gen`), runs `hmi.rtl_tb`, returns the parsed `result.json`: `x` (n × 6 words after each tick), `u` (n × 2), `status` (n), `tick_count`.
- `compare(seg: Segment, result: dict) -> Verdict` — `Verdict(ok: bool, n: int, first_tick: int | None, field: str | None, detail: str)`; the twin side is `replay_segment(seg)` (state after tick k = `x_p[k+1]` or `x_p_end`).
- `to_physical(seg: Segment, result: dict) -> dict(t, x, u)` — `t[k] = (seg.start_tick + k + 1) * Ts` (state after tick k), x and u in physical units, for `LivePlots.set_overlay`.
- CLI: `python -m hmi.rtl_replay JOB_DIR` runs `run_job`, prints `PROGRESS k n` lines (from the testbench, every 100 ticks) and finally `DONE path/to/result.json`; exit code 0 on success.

- [ ] **Step 1: Write failing tests**
  - `test_slice_mid_segment_replays_exactly`: engine flies 300 ticks with a setpoint at 0, a same-format retune at 120 and kicks at 150–170; `s = slice_segment(seg, 100, 150)`; `replay_segment(s)` equals `seg.x_p[100:250]`, `seg.u[100:250]`, `seg.flags[100:250]`; `s.events` contains the K event at offset 20.
  - `test_last_window`: `last_window(seg, 0.05).n_ticks == 50` and `start_tick == seg.start_tick + seg.n_ticks - 50`; a window longer than the segment returns the whole segment.
  - `test_compare_reports_first_mismatch`: build a fake result from `replay_segment` (correct), `compare(...).ok`; change `u[37][1]` by 1 → `ok is False`, `first_tick == 37`, `field == "u"`.
  - `test_write_job` (no simulator): `job.json` round-trips; the header contains `` `define LQR_W 18 `` and the K reset literal equals `render_vh` of the segment's consts.
  - `test_rtl_matches_twin_with_events` (skip without `iverilog`): flight with setpoint, kick large enough to clamp, same-format retune, all inside a 400-tick window starting mid-segment; `compare(seg_window, run_job(...)).ok` and the window has `"x_ref"`, `"K"`, `"dist"` events and some clamp flag.
  - `test_rtl_other_word_length_and_nmac` (skip without `iverilog`): W=12, `n_mac=6, mul_lat=1`, 200 ticks with a step → ok.
  - `test_cli_progress` (skip without `iverilog`): `subprocess.run([sys.executable, "-m", "hmi.rtl_replay", job_dir])` prints at least one `PROGRESS` line and a `DONE` line; exit 0.
- [ ] **Step 2:** Run `python -m pytest tests/test_rtl_replay.py -v`; expect ImportError.
- [ ] **Step 3: Implement.** Testbench per tick k: if the event has `x_ref` write XREF0..5, if `K` write K0..11, then COMMIT if either was written; if `dist`, write DIST0..1; write `CTRL = STEP`; `await RisingEdge(dut.tick_done)` then one `FallingEdge`; read `x_flat_o`, `u_flat`, `status_o` directly (no bus cycles); if STATUS ≠ 0 clear it with a W1C bus write. Setup: hard reset, write X0, `CTRL = SOFT_RESET | LOAD_X0`, write XREF from `x_ref0`, COMMIT (K, UFF, UMIN, UMAX come from the job's header reset values).
- [ ] **Step 4:** Run `python -m pytest tests -q`; all pass.
- [ ] **Step 5: Commit** `feat(hmi): replay flight segments through the Verilog with cocotb`

---

### Task 2: "Run in RTL" in the HMI

**Files:** Create `hmi/rtl_panel.py`; Modify `hmi/app.py`, `hmi/controls.py` (place the panel), `docs/hmi.md`, `README.md`; Test `tests/test_hmi_gui.py`

**Interfaces — Consumes:** Task 1 `last_window`, `write_job`, `compare`, `to_physical`, CLI; Plan 2 `LivePlots.set_overlay`.

**Interfaces — Produces:**
- `RtlPanel(QGroupBox)` "Hardware check (Verilog via cocotb)": combo *Replay last* 1/2/5/10/30 s (default 5), combo *N_MAC* 1/2/3/6, plus 12 since 2026-12-18 (default 2), combo *Multiplier latency* 0/1/2 (default 0), button *Run in RTL* (becomes *Cancel* while running), `QProgressBar`, verdict label. Signals `run_requested(float seconds, int n_mac, int mul_lat)`, `cancel_requested()`; slots `set_running(bool)`, `set_progress(int k, int n)`, `show_verdict(ok: bool, text: str)`.
- `MainWindow.run_rtl(seconds, n_mac, mul_lat)`: pauses the live run, cuts `last_window(engine.segment, seconds)` (refuses with a message if it has no ticks), writes the job under `build/hmi_rtl/<n>/`, starts `QProcess` with `sys.executable -m hmi.rtl_replay JOB_DIR`, parses `PROGRESS`/`DONE` lines, then compares and calls `plots.set_overlay(to_physical(...))` and `show_verdict`. Verdict text: `bit-exact: 5000 of 5000 ticks match (W=18, N_MAC=2, MUL_LAT=0)` in green, or `MISMATCH at t = 12.345 s (tick k): field u` in red. Process errors (no `iverilog`, build failure) show the last lines of stderr in red. Cancel kills the process. If the engine was reset while the job ran (its tick counter went backwards or the segment is gone), the result is discarded with a message. `MainWindow.rtl_process` exposes the `QProcess` for tests.
- [ ] **Step 1: Write failing tests**
  - `test_rtl_panel_signals`: clicking *Run in RTL* emits `run_requested(5.0, 2, 0)`; after `set_running(True)` the button reads *Cancel* and clicking emits `cancel_requested`.
  - `test_run_rtl_end_to_end` (skip without `iverilog`): fly 0.4 s with a setpoint, `run_rtl(0.3, 2, 0)`, wait for the process (`rtl_process.waitForFinished(120000)` then process events); verdict ok and contains `300 of 300`; overlay set with 300 points whose last time equals the engine's last tick time.
  - `test_reset_during_job_discards_overlay` (skip without `iverilog`): start a job, call `reset()`, wait; overlay is None and the message says the result was discarded.
  - `test_run_rtl_empty_segment`: right after `reset()`, `run_rtl` shows "nothing to replay" and starts no process.
- [ ] **Step 2:** Run; expect failures.
- [ ] **Step 3: Implement**; docs/hmi.md section "Run in RTL" (what is replayed, speed, what bit-exact means, the N_MAC / latency options, what a mismatch would mean); README status line for Plan 3.
- [ ] **Step 4:** Run `python -m pytest tests sim -q`; all pass. Refresh `docs/img/hmi_live.png` with an RTL overlay and verdict.
- [ ] **Step 5: Commit** `feat(hmi): Run in RTL button with overlay and mismatch flag`

# Nonlinear Plant and Fixed-Point Study Implementation Plan (Plan 4 of 4)

> **Status: completed and merged to `main`.** Kept as the record of how the work was planned: the step boxes were not ticked, and branch instructions no longer apply.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add the nonlinear planar-quadrotor plant (float model, bit-exact integer twin, CORDIC-based RTL, closed loop on-chip) and run the controller word-length study from 8 to 24 bits, with the simulation setup made safe for parallel sweeps.

**Architecture:** Same pattern as Plan 1: Python owns the arithmetic contract (the twin), a generator emits constants into `lqr_params.vh`, RTL reproduces the twin bit for bit, cocotb proves it. The nonlinear plant is a sequenced datapath (one time-shared WP×WP multiplier plus an iterative CORDIC) behind the same port interface as `plant_linear`, selected in `lqr_system` by a `PLANT` parameter. The study is pure Python over the twin (fast, parallel by process), with RTL spot checks through the parallel-safe cocotb runner, plus a Quartus sweep script that Eyad runs on Windows.

**Tech Stack:** Verilog-2001; Python 3.10+ (numpy, scipy, python-control, pytest, pytest-xdist, cocotb 2.x); Icarus Verilog; matplotlib (study plots only, `requirements-study.txt`); Quartus Prime Lite on Windows (sweep script only).

**Spec:** `docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md` (§5 stage 2, §6.1, §6.2, §6.3 `plant_nonlinear`, §8.3, §8.5). Builds on `docs/superpowers/plans/2026-12-11-lqr-core-and-closed-loop.md` (Plan 1).

**Branch:** `feature/nonlinear-plant-fxp-study`, branched from `feature/lqr-core-closed-loop`. Do not merge. A parallel branch (HMI, Plans 2–3) also edits `model/` and `sim/`: prefer new files; keep edits to shared files (`model/twin.py`, `model/formats.py`, `model/gen_params.py`, `sim/conftest.py`, `rtl/lqr_system.v`, `rtl/lqr_core.v`, `requirements.txt`) small, additive and backward compatible (new keyword arguments with defaults, no renames).

## Global Constraints

- Everything in Plan 1's Global Constraints still holds (device, Verilog-2001, Icarus `-g2005`, rounding definitions, exact accumulation, `W` in 8..24, default `W=18`, `WP=32`).
- Controller rounding (`mode`, RTL `ROUND`) and plant rounding (`pmode`, RTL `PROUND`) are independent. Default for both: `nearest`. `plant_to_ctrl` belongs to the controller (sensor quantization) and uses `mode`.
- The default build (`N_MAC=2`, `MUL_LAT=0`, `PLANT=0` linear, both roundings nearest) must keep its current cycle timing and its committed generated header changes only by the new additive defines.
- Nonlinear plant: absolute thrust input `F = u + d` (no hover subtraction), same ports as `plant_linear` (`uhover_flat` accepted and unused).
- No physical constant without a cited source (`model/params.py` already covers m, I, L, g, F_max, Ts; the nonlinear plant uses only these).
- Every generated file stays reproducible by `python -m model.gen_params --W 18` and checked by `scripts/check_generated.py`.

## Review Focus

1. **Two sweep workers build the same or different configs at the same time** → each config has its own generated-header dir and build dir; a reader never sees a half-written header. Test: `test_parallel_gen_no_torn_reads` (Task 1).
2. **Angle exactly at ±π, ±π/2, or many turns away (|θ| up to the WP range)** → reduction and fold give the same sin/cos as the twin, no overflow. Test: `test_nl_angle_edges` (Task 6, RTL) and `test_reduce_angle_edges` (Task 5, twin).
3. **Thrust clamp at 0 on both rotors (free fall) or F_max with d added** → `S`, `D` are exact in W+2 bits; plant stays bit-exact. Test: scenario `nl_freefall_kick` (Task 7).
4. **Controller rounding trunc with plant rounding nearest (and the reverse)** → RTL equals twin; changing `mode` does not alter plant-only arithmetic. Test: `test_mode_pmode_independent` (Task 2) and `test_system_mixed_rounding` (Task 2).
5. **Word length so short the loop diverges (W=8)** → twin and RTL still agree bit for bit while saturating; the study reports "unstable" instead of crashing. Test: `test_study_handles_divergence` (Task 8) and RTL spot check at W=8 (Task 8).

---

## File Structure

```
model/fixed.py            (unchanged)
model/formats.py          + Formats.pmode, choose(..., pmode=)
model/gen_params.py       + --pmode, LQR_PROUND, LQR_NL_* defines, JSON "nl", atomic writes
model/twin.py             plant_step uses f.pmode; run_loop(..., plant_step_fn=None)
model/nonlinear.py        NEW float nonlinear plant: step_float, rk4 truth, closed-loop sim
model/twin_nl.py          NEW NLConsts, make_nl_consts, reduce_angle, cordic, nl_plant_step
model/study.py            NEW study runs and metrics (pure functions)
scripts/fxp_study.py      NEW CLI: sweep, CSV, markdown, plots, optional RTL spot checks
scripts/quartus_sweep.py  NEW CLI for Eyad's PC: compile configs, parse summaries to CSV
rtl/lqr_core.v            balanced adder tree, TREE_LAT pipeline stage when N_MAC >= 6
rtl/plant_linear.v        ROUND default `LQR_PROUND
rtl/cordic_sincos.v       NEW iterative CORDIC
rtl/plant_nonlinear.v     NEW nonlinear plant datapath
rtl/lqr_system.v          + PROUND, PLANT params; LAT_C/LAT_P from the blocks' formulas
rtl/de10lite_top.v        + PLANT param pass-through
sim/conftest.py           config-keyed gen dirs, build dir keyed on includes
sim/test_cordic.py, sim/test_plant_nonlinear.py, sim/test_study_rtl.py   NEW
sim/scenarios_nl.py       NEW nonlinear closed-loop scenarios
tests/test_parallel_sim.py, tests/test_nonlinear.py, tests/test_twin_nl.py, tests/test_study.py   NEW
requirements.txt (+pytest-xdist), requirements-study.txt (matplotlib)
docs/results/fxp_study.md (+ docs/results/fxp_study/*.csv, *.png)
```

---

### Task 1: Parallel-safe simulation setup

**Files:** Modify `sim/conftest.py`, `model/gen_params.py` (write path only), `requirements.txt`, `.github/workflows/ci.yml`. Create `tests/test_parallel_sim.py`.

**Interfaces — Produces:**
- `conftest.gen_dir(W, WP=32, mode="nearest", pmode="nearest") -> Path`: `sim/sim_build_lqr_gen_W{W}_WP{WP}_{mode}_{pmode}`. Existing calls `gen_dir(W)` keep working.
- `conftest.gen_params_for(W, WP=32, mode="nearest", pmode="nearest") -> (Path, Formats)`. (`pmode` argument is accepted but only forwarded once Task 2 lands; until then pass it only if `nearest`.)
- `gen_params.main(...)` writes each file atomically: write `<name>.tmp.<pid>.<random>` in the same dir, then `os.replace`; skips the write when the existing content is identical.
- `build_and_test(...)` build dir tag also hashes the resolved `includes` list, so two tests with the same HDL parameters but different headers never share a build dir.
- Readers of a per-config `default.json` (`sim/test_lqr_core.py`, `sim/test_plant_linear.py`, `sim/scenarios.py`) look it up with the same key the runner used: the runner passes `LQR_GEN_DIR` in `extra_env`; readers use `os.environ["LQR_GEN_DIR"]` when set, else `gen_dir(W)`.

- [ ] **Step 1: Failing tests** in `tests/test_parallel_sim.py`:
  - `test_gen_dir_keyed_on_config`: `gen_dir(18) != gen_dir(18, WP=30) != gen_dir(18, mode="trunc")`, all under `sim/`.
  - `test_parallel_gen_no_torn_reads`: 8 threads call `gen_params.main(W=12, out_vh=p, out_json=q)` on the same paths while 8 threads read `p` 200 times each; every read is either absent or equals a reference render (`render_vh`), never partial.
  - `test_build_dir_differs_by_includes`: the helper `conftest._build_dir(toplevel, params, includes)` (factor it out) returns different paths for two include lists.
- [ ] **Step 2:** `python -m pytest tests/test_parallel_sim.py -v` → FAIL.
- [ ] **Step 3:** Implement. Add `pytest-xdist` to `requirements.txt`; CI runs `python -m pytest tests sim -v -n auto`.
- [ ] **Step 4:** `python -m pytest tests sim -q -n auto` → all pass (91 + new).
- [ ] **Step 5:** Commit `test(sim): parallel-safe generated headers and build dirs`.

### Task 2: Separate plant rounding mode

**Files:** Modify `model/formats.py`, `model/twin.py`, `model/gen_params.py`, `rtl/plant_linear.v`, `rtl/lqr_system.v`, `sim/conftest.py` (forward `pmode`), `sim/test_lqr_system.py` (one new runner), `tests/test_twin.py` (new tests). Regenerate `rtl/gen/lqr_params.vh`, `sim/vectors/default.json`.

**Interfaces — Produces:**
- `Formats.pmode: str = "nearest"` (last field, default keeps old constructors working); `choose(W, WP=32, mode="nearest", pmode="nearest")`.
- `twin.plant_step` rounds with `f.pmode`; `ctrl_step` and `plant_to_ctrl` keep `f.mode`.
- Header: `` `define LQR_PROUND 1 `` (1 nearest, 0 trunc); JSON `formats` gains `"pmode"`; CLI `--pmode`.
- `plant_linear` parameter `ROUND` default `` `LQR_PROUND `` (its header check compares against `LQR_PROUND`). `lqr_system` gains `parameter PROUND = `LQR_PROUND` wired to the plant; `ROUND` stays wired to `lqr_core` and the `plant_to_ctrl` converters.

- [ ] **Step 1: Failing tests:**
  - `tests/test_twin.py::test_mode_pmode_independent`: with `f = choose(18)`, `ft = replace(f, mode="trunc")`, `fp = replace(f, pmode="trunc")`: `plant_step` under `ft` equals under `f` for 50 random states; under `fp` differs for at least one.
  - `tests/test_twin.py::test_choose_pmode`: `choose(18, pmode="trunc").pmode == "trunc"`, other fields equal `choose(18)`'s; unknown pmode → `ValueError`.
  - `sim/test_lqr_system.py::test_system_mixed_rounding`: run scenarios `step_x` and `kick` at W=18 for `(ROUND, PROUND) in [(0,1), (1,0)]`, header generated with matching `mode`/`pmode`; RTL equals `twin.run_loop` every tick.
- [ ] **Step 2:** Run → FAIL.
- [ ] **Step 3:** Implement; `python -m model.gen_params --W 18`; `python scripts/check_generated.py` → OK.
- [ ] **Step 4:** Full suite `-n auto` → pass.
- [ ] **Step 5:** Commit `feat: independent plant rounding mode (pmode / PROUND)`.

### Task 3: Balanced, pipelined adder tree for N_MAC = 6 and 12

**Files:** Modify `rtl/lqr_core.v`, `rtl/lqr_system.v` (LAT_C formula), `sim/test_lqr_core.py`, `sim/test_lqr_system.py` (latency formula and an N_MAC=12 closed-loop run).

**Why:** stage 1 of `lqr_core` sums the `N_MAC` partial accumulators with a serial chain of `N_MAC−1` adders of `AW = 2W+3` bits feeding round/saturate in the same cycle. At `N_MAC=12` that is 11 chained adders (up to 51 bits at W=24) plus rounding at 50 MHz.

**Interfaces — Produces:**
- `lqr_core` localparam `TREE_LAT = (N_MAC >= 6) ? 1 : 0`; `LATENCY = 12/N_MAC + MUL_LAT + 2 + TREE_LAT`. Default (`N_MAC=2`) timing unchanged.
- The partial sums are added by a balanced binary tree (depth `ceil(log2 N_MAC)`; pad to the next power of two with zeros, generate loops per level). When `TREE_LAT=1` the two row sums are registered after the tree; round/saturate then reads the registers one cycle later. Header comment's timing table updated.
- `lqr_system` `LAT_C = 12/N_MAC + MUL_LAT + 2 + ((N_MAC >= 6) ? 1 : 0)`.

- [ ] **Step 1: Failing tests:** extend the documented-latency assertion in `sim/test_lqr_core.py` to the new formula and parametrize the core runner over `N_MAC in (1,2,3,6,12)` × `MUL_LAT in (0,2)` at W=18, plus `N_MAC=12` at W=8 and W=24 (bit-exact vs `ctrl_step`, random + extreme inputs as existing tests). `sim/test_lqr_system.py::test_system_nmac12`: scenario `kick_saturating`, `N_MAC=12`, `MUL_LAT=2`, bit-exact, and `TICK_LATENCY` equals the formula.
- [ ] **Step 2:** Run → FAIL (latency mismatch at N_MAC ≥ 6).
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** `python -m pytest sim/test_lqr_core.py sim/test_lqr_system.py -n auto` → pass.
- [ ] **Step 5:** Commit `perf(rtl): balanced pipelined adder tree in lqr_core for N_MAC>=6`.

### Task 4: Float nonlinear plant model

**Files:** Create `model/nonlinear.py`, `tests/test_nonlinear.py`.

**Discretization (decided):** per tick, with absolute thrusts `F` held constant over `Ts` and acceleration evaluated at the start of the tick ("constant-acceleration step"):

```
a   = nonlinear accelerations at (θ_k, F)       # plant.nonlinear_deriv rows 3..5
dv  = Ts·a                                      # [dvx, dvz, dω]
p'  = p + Ts·(v + dv/2)                         # for (px,vx), (pz,vz), (θ,ω)
v'  = v + dv
```
θ̈ is exactly constant over a tick, so (θ, ω) are exact; at θ=0 the scheme equals the ZOH linear plant's z and θ chains. The twin (Task 5) implements the same formulas in integers.

**Interfaces — Produces:**
- `nonlinear.step_float(x, F, p) -> np.ndarray` (one tick, absolute thrusts)
- `nonlinear.step_rk4(x, F, p, substeps=20) -> np.ndarray` (continuous-time truth, RK4 over `Ts`)
- `nonlinear.simulate_float_nl(K, x0, x_ref, n, u_ff, u_min, u_max, d=None, p=PARAMS, stepper=step_float) -> dict(x: (n+1,6), u: (n,2))`, control law identical to `plant.simulate_float` (`u = clip(u_ff − K(x−x_ref))`, plant gets `u + d`).

- [ ] **Step 1: Failing tests** in `tests/test_nonlinear.py`:
  - `test_hover_fixed_point`: `step_float(0, [mg/2]*2)` equals 0 (atol 1e-15).
  - `test_matches_linear_small_angle`: from θ=1e-3, random small v, input hover+1e-3 N: one `step_float` vs `Ad x + Bd δF` within 1e-6 absolute per state.
  - `test_discretization_close_to_rk4`: closed loop `step_x`-like (x_ref px=1 m) for 3 s with `step_float` vs `step_rk4`: max |Δpx|, |Δpz| < 1e-3 m, |Δθ| < 1e-3 rad.
  - `test_large_angle_recovers`: θ0 = 1.0 rad, x_ref 0, 5 s: final |px|,|pz| < 0.05 m, |θ| < 0.02 rad (LQR still stabilizes at 57°).
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** Run → PASS. (If `test_large_angle_recovers` fails because LQR genuinely cannot recover, lower θ0 to the largest recoverable value in 0.1 rad steps and document it in the docstring; do not change gains.)
- [ ] **Step 5:** Commit `feat(model): float nonlinear planar quadrotor`.

### Task 5: Bit-exact nonlinear twin and generated constants

**Files:** Create `model/twin_nl.py`, `tests/test_twin_nl.py`. Modify `model/gen_params.py` (NL defines + JSON `"nl"`), `model/twin.py` (`run_loop(..., plant_step_fn=None)`). Regenerate committed files.

**Interfaces — Produces:**
- `twin_nl.NLConsts` frozen dataclass of ints: `KTM` (Ts/m, frac `FTM`), `TG` (Ts·g, frac FP), `KTLI` (Ts·L/I, frac `FTLI`), `KTS` (Ts, frac `FTS`), `PI`, `HALF_PI`, `TWO_PI` (frac FP), `ATAN: list` (atan 2^-i, frac FC, i < NC), `CINV` (Π 1/√(1+2^-2i), frac FC), and the ints `FTM, FTLI, FTS, FC, NC`. All constants are WP-bit words; fractions from `formats._frac_const` (largest that fits). `FC = WP − 2`, `NC = 24`.
- `twin_nl.make_nl_consts(f: Formats, p: dict) -> NLConsts`; requires `FC >= FP` and all shifts below ≥ 0 (`ValueError` otherwise).
- `twin_nl.reduce_angle(t: int, n: NLConsts) -> (t_r: int, neg: bool)`, `twin_nl.cordic(z: int, n) -> (sin: int, cos: int)` (frac FC, before the fold sign), `twin_nl.nl_plant_step(x_p, u, d, c: Consts, n: NLConsts, f: Formats) -> (x_p', sat: bool)`.
- `twin.run_loop(..., plant_step_fn=None)`: `plant_step_fn(x_p, u, d) -> (x_p', sat)`; default is the linear `plant_step`.
- Header defines `LQR_NL_KTM, LQR_NL_TG, LQR_NL_KTLI, LQR_NL_KTS, LQR_NL_PI, LQR_NL_HALF_PI, LQR_NL_TWO_PI` (WP-bit literals), `LQR_NL_FTM, LQR_NL_FTLI, LQR_NL_FTS, LQR_NL_FC, LQR_NL_NC`, `LQR_NL_ATAN` (NC × WP flattened, element 0 in LSBs), `LQR_NL_CINV`.

**Arithmetic contract** (RTL must match exactly; `rs = round_shift(·,·, f.pmode)`, `sat = saturate(·, WP)`, every `sat` ORs into the plant flag):
```
F_j  = u_j + d_j                    S = F_0 + F_1     D = F_0 − F_1        # exact, frac FU
t = x_p[2]
while t >  PI: t -= TWO_PI          while t < −PI: t += TWO_PI             # exact
neg = False
if   t >  HALF_PI: t =  PI − t; neg = True
elif t < −HALF_PI: t = −PI − t; neg = True
z = t << (FC − FP);  xc = CINV;  yc = 0
for i in 0..NC−1:                   # >> is arithmetic (floor); simultaneous update
    if z >= 0: xc, yc, z = xc − (yc >> i), yc + (xc >> i), z − ATAN[i]
    else:      xc, yc, z = xc + (yc >> i), yc − (xc >> i), z + ATAN[i]
sn = yc;  cs = −xc if neg else xc
Sm  = sat(rs(KTM·S,  FTM + FU − FP))
dvx = sat(−rs(Sm·sn, FC))
dvz = sat(rs(Sm·cs, FC) − TG)
dw  = sat(rs(KTLI·D, FTLI + FU − FP))
for (p, v, dv) in ((0,3,dvx), (1,4,dvz), (2,5,dw)):
    h     = x_p[v] + rs(dv, 1)                                            # exact
    x'[p] = sat(x_p[p] + rs(KTS·h, FTS))
    x'[v] = sat(x_p[v] + dv)
```
θ in the state is not wrapped (only the copy fed to CORDIC).

- [ ] **Step 1: Failing tests** in `tests/test_twin_nl.py`:
  - `test_cordic_accuracy`: for 2001 angles evenly in [−π/2, π/2], |sin − sin_ref|, |cos − cos_ref| < 2^−(NC−2) (in real units).
  - `test_reduce_angle_edges`: θ ∈ {0, ±π/2, ±π, ±π±1 LSB, ±3π, ±10, the WP range limits}: `sin/cos` after reduce+fold+cordic within 1e-6 of `math.sin/cos(θ)`.
  - `test_nl_step_matches_float`: 200 random states (|θ| ≤ 3) and thrusts in [0, F_max]: one `nl_plant_step` vs `nonlinear.step_float` within 1e-6 per state (real units).
  - `test_nl_loop_tracks_float`: W=18, `ctrl_step` + `nl_plant_step` via `run_loop(plant_step_fn=...)`, step to px=pz=1 m for 3 s: max error vs `simulate_float_nl` < 0.01 m / 0.01 rad.
  - `test_nl_plant_error_below_controller_error`: float controller + integer NL plant vs all-float NL: RMS error < 10 % of the W=18 twin's RMS error (justifies WP=32 for the nonlinear plant too).
  - `test_generator_nl_roundtrip`: generated header contains `LQR_NL_NC 24` and the JSON `"nl"` equals `make_nl_consts(...)` as dict.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement; regenerate; `check_generated.py` → OK. **Step 4:** Run full Python tests → PASS.
- [ ] **Step 5:** Commit `feat(model): bit-exact nonlinear plant twin with CORDIC`.

### Task 6: CORDIC and nonlinear plant RTL

**Files:** Create `rtl/cordic_sincos.v`, `rtl/plant_nonlinear.v`, `sim/test_cordic.py`, `sim/test_plant_nonlinear.py`. Add both RTL files to `quartus/lqr_fpga.qsf`.

**Interfaces — Produces:**
- `cordic_sincos #(WC, NC, ATAN, CINV) (clk, rst, start, input signed [WC-1:0] z, output reg busy, done, output reg signed [WC-1:0] sin, cos)`: one iteration per cycle; `done` pulses after `NC` iterations (+1 load cycle); equals `twin_nl.cordic`.
- `plant_nonlinear`: same parameter list and ports as `plant_linear` (plus `MUL_LAT`), constants from the `LQR_NL_*` defines, rounding `PROUND` default `` `LQR_PROUND ``. Sequencer: snapshot `S, D` → reduce (one subtract per cycle) → fold → CORDIC → seven multiply/round ops on one `fxp_mul #(WP, WP, MUL_LAT)` → commit all six states at once. Same `load`, `start`, `done`, `sat`, `rst` semantics as `plant_linear`. Localparam `LATENCY` is the worst case (maximum reduction iterations) and the header documents the exact cycle count; `done` timing may depend on θ, so `lqr_system` waits for `done` (it already does).

- [ ] **Step 1: Failing tests:**
  - `sim/test_cordic.py`: 500 random `z` in the CORDIC range plus ±π/2 (FC) → bit-exact with `twin_nl.cordic`.
  - `sim/test_plant_nonlinear.py`: 300 random steps (states inside the (WP,FP) range, thrusts incl. 0 and u_max, d ≠ 0) bit-exact (states and `sat`) with `nl_plant_step`; `test_nl_angle_edges` (θ = ±π, ±π/2, ±π ± 1 LSB, near ±(2^(WP−1−FP))); a saturating case; `load`/`start while busy`/`rst mid-step` as in `test_plant_linear`; runners for `MUL_LAT in (0, 2)` and `PROUND in (0, 1)`.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** `python -m pytest sim/test_cordic.py sim/test_plant_nonlinear.py -n auto` → PASS.
- [ ] **Step 5:** Commit `feat(rtl): CORDIC sin/cos and nonlinear plant`.

### Task 7: Nonlinear plant in the closed loop

**Files:** Modify `rtl/lqr_system.v` (`parameter PLANT = 0`, generate-select the plant), `rtl/de10lite_top.v` (pass `PLANT`), `docs/register_map.md` (ID unchanged; note PLANT is build-time). Create `sim/scenarios_nl.py`, add runners to `sim/test_lqr_system.py` (or a new `sim/test_lqr_system_nl.py`, preferred, to keep the shared file small).

**Interfaces — Produces:** `lqr_system #(.PLANT(1))` closes the loop around `plant_nonlinear`; `TICK_LATENCY` becomes a worst-case figure when `PLANT=1` (doc), STEP-mode tests wait on `tick_done`. `scenarios_nl.SCENARIOS_NL` (physical units, same schema as `scenarios.SCENARIOS`): `nl_hover`, `nl_step_x` (1 m), `nl_large_angle` (θ0 = Task 4's recoverable angle), `nl_large_step` (px 3 m), `nl_freefall_kick` (d = −F_max on both rotors for 20 ms, then recover).

- [ ] **Step 1: Failing test** `test_system_nonlinear`: each `SCENARIOS_NL` scenario at W=18, `PLANT=1`, RTL state/U/STATUS equal `twin.run_loop(plant_step_fn=nl_plant_step…)` every tick; plus `nl_large_angle` at `N_MAC=12, MUL_LAT=2` and at `ROUND=0`.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** Full suite `-n auto` → PASS.
- [ ] **Step 5:** Commit `feat(rtl): selectable nonlinear plant in lqr_system`.

### Task 8: Word-length study (8 to 24 bits)

**Files:** Create `model/study.py`, `scripts/fxp_study.py`, `requirements-study.txt` (`matplotlib`), `tests/test_study.py`, `sim/test_study_rtl.py`.

**Interfaces — Produces:**
- `study.STUDY_SCENARIOS`: `hover_offset` (x0 = [0.1, 0.1, 0.1, 0, 0, 0]), `step_xz` (1 m, 1 m), `kick` (as Plan 1), `large_angle`, `large_step` (3 m); 4000 ticks each.
- `study.run_one(W: int, mode: str, plant: str, scenario: str) -> dict` with keys `W, mode, plant, scenario, rms_pos, rms_theta, max_pos, max_theta` (fixed vs float of the same plant and same discretization), `ss_rms_theta` (RMS θ over the last 1000 ticks, the limit-cycle residual), `converged` (final |px−ref|,|pz−ref| < 0.02 m and |θ| < 0.02 rad), `flags` (OR of all tick flags), `plant_sat_ticks`.
- `study.plant_only_baseline(plant: str, scenario: str) -> dict` (float controller + integer plant).
- `scripts/fxp_study.py [--W 8..24] [--modes nearest trunc] [--plants linear nonlinear] [--jobs N] [--rtl] --out docs/results/fxp_study`: runs `run_one` over the grid with `multiprocessing`, writes `results.csv`, `docs/results/fxp_study.md` (tables: minimum converging W per plant/mode/scenario; RMS error vs W; plant-only baseline) and PNGs (RMS position error vs W, log scale, one line per mode × plant; θ trajectory of `large_angle` linear vs nonlinear at W=18 and at the smallest converging W). `--rtl` runs `pytest sim/test_study_rtl.py -n <jobs>` with `LQR_SWEEP=1`.
- `sim/test_study_rtl.py`: closed-loop RTL vs twin bit-exact for `W in (8, 24)` × `PLANT in (0, 1)` by default; `W in 8..24` when env `LQR_SWEEP=1`.

- [ ] **Step 1: Failing tests** in `tests/test_study.py`: `test_run_one_keys_and_types`; `test_error_decreases_with_W` (`rms_pos` at W=10 > W=16 > W=22, linear `step_xz`); `test_study_handles_divergence` (W=8 `large_step` returns a dict with finite or `inf` metrics and `converged` False or True, no exception); `test_cli_small_grid(tmp_path)` (`--W 12 18 --plants linear --modes nearest` writes CSV with 1·2·5 rows and the markdown).
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** Run → PASS; `python -m pytest sim/test_study_rtl.py -n auto` → PASS.
- [ ] **Step 5:** Run the full study: `python scripts/fxp_study.py --jobs 4 --rtl --out docs/results/fxp_study`, write the findings section of `docs/results/fxp_study.md` from the numbers (no claims the CSV does not show).
- [ ] **Step 6:** Commit `feat(study): controller word-length sweep 8-24 bits with results`.

### Task 9: Quartus sweep script (runs on Eyad's PC)

**Files:** Create `scripts/quartus_sweep.py`, `tests/test_quartus_sweep.py`, `docs/results/quartus_sweep.md` (how to run; table filled by the script). Modify `quartus/README.md` (one section).

**Interfaces — Produces:** `quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 [--mul-lat 0] [--quartus-bin PATH]`: for each config copies `quartus/` to `build/quartus_sweep/<tag>/`, regenerates `lqr_params.vh` there (search path override), appends `set_parameter` lines for `N_MAC`, `MUL_LAT`, `PLANT`, runs `quartus_sh -t build.tcl`, then `parse_fit_summary(text) -> dict` (total LEs, registers, 9-bit multipliers, memory bits) and `parse_sta_summary(text) -> dict` (worst setup slack per clock/corner) and appends a row to `docs/results/quartus_sweep.csv`. `--dry-run` prints the commands.

- [ ] **Step 1: Failing tests:** parsers on short fixture strings in the test file, labelled in a comment as hand-written fixtures in the documented `.summary` layout (`Total logic elements : 1,234 / 49,760 ( 2 % )`, `Slack : -0.123`); `--dry-run` for 2 configs prints 2 `quartus_sh` commands and writes the per-config header with the right `LQR_W`.
- [ ] **Step 2:** FAIL. **Step 3:** Implement. **Step 4:** PASS.
- [ ] **Step 5:** Commit `feat(scripts): Quartus configuration sweep`.

### Task 10: Docs and final check

**Files:** `README.md` (nonlinear plant, study, how to run), spec §10 stage status line (append only), `docs/results/fxp_study.md` final pass.

- [ ] **Step 1:** `python scripts/check_generated.py` and `python -m pytest tests sim -n auto` → all pass; record the counts.
- [ ] **Step 2:** Commit `docs: nonlinear plant and fixed-point study`; push the branch.

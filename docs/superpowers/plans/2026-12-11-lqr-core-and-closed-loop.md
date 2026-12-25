# LQR Core and Closed Loop Implementation Plan (Plan 1 of 4)

> **Status: completed and merged to `main`.** Kept as the record of how the work was planned: the step boxes were not ticked, and branch instructions no longer apply.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A planar-quadrotor LQR controller and linear plant in fixed-point Verilog, closed in a loop on-chip, proven bit-exact against a Python twin and compiled in Quartus for the DE10-Lite.

**Architecture:** Python owns the model, gain design, fixed-point formats and a bit-exact integer twin; a generator emits a Verilog include with formats and constants. RTL is small parameterized modules (`fxp_*`, `lqr_core`, `plant_linear`, `regfile`, `lqr_system`) wrapped by `de10lite_top` with a UART host bridge. cocotb tests (Icarus default) compare every RTL output bit-for-bit against the twin.

**Tech Stack:** Verilog-2001; Python 3.10+ with numpy, scipy, python-control, pytest, cocotb (Python runner `cocotb_tools.runner.get_runner`); Icarus Verilog (WSL); Quartus Prime Lite (Windows); MATLAB (cross-check only).

**Spec:** `docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md`

**Scope:** Design stages 1–4 plus CI. Later plans: (2) HMI live mode, (3) HMI RTL mode, (4) nonlinear plant + fixed-point study.

## Global Constraints

- Device `10M50DAF484C7G`; board clock `MAX10_CLK1_50` = 50 MHz; default build must meet 50 MHz in Timing Analyzer.
- Synthesizable RTL is Verilog-2001 (no SystemVerilog), must build in both Icarus (`iverilog -g2005`) and Quartus.
- Signed two's complement throughout. Controller word length `W` parameter, supported range 8–24, default 18.
- Rounding: `ROUND_NEAREST` = add `2^(s-1)` then arithmetic shift right by `s` (round half toward +∞); `ROUND_TRUNC` = arithmetic shift right (floor). Overflow always saturates and sets a sticky flag.
- Accumulation is exact (width `2·W + 3`); rounding happens once per output, so results are independent of `N_MAC`.
- States `x = [px, pz, θ, vx, vz, ω]`, inputs `u = [F1, F2]`; `K` is 2×6, stored row-major.
- Control law: `u = clamp(u_ff − K·(x − x_ref), u_min, u_max)`; plant input is `u − u_ff + d`.
- Plant word length `WP` parameter, default 32 (raised from 27 in Task 3: plant-only error at 27 bits was 63 % of controller error), strictly wider than `W`.
- Python, cocotb and Icarus run in WSL; Quartus on Windows. Simulator chosen by env var `SIM` (default `icarus`).
- No physical constant without a cited source in `model/params.py`.

## Review Focus

1. **Host writes gains or reference mid-step** → new values take effect atomically at the next tick, never half-applied. Test: `test_shadow_update_atomic` (Task 7).
2. **Most-negative values** (`−2^(W−1)`) in `x − x_ref` or `u_ff − K·e` → saturate, set flag, no wraparound. Test: `test_error_saturates_at_extremes` (Task 5).
3. **Negative half-LSB rounding** → RTL and twin agree on round-half-up for negative numbers. Test: `test_round_negative_half` (Task 1 and Task 4).
4. **`start` pulsed while busy, or reset mid-step** → ignored while busy; reset returns to idle with outputs zero. Test: `test_start_while_busy_ignored` (Task 5).
5. **Thrust clamp active** (big disturbance drives a rotor to 0 or `F_max`) → loop stays bit-exact and recovers. Test: scenario `kick_saturating` (Task 7).

---

## File Structure

```
requirements.txt
model/__init__.py
model/fixed.py          QFormat, quantize, round_shift, saturate
model/params.py         cited physical params, Ts, default Q/R
model/plant.py          continuous A,B; ZOH discretize; float sim
model/gains.py          dlqr wrapper
model/formats.py        range analysis -> per-signal formats
model/twin.py           bit-exact integer controller + plant + loop
model/gen_params.py     writes rtl/gen/lqr_params.vh and sim/vectors/default.json
tests/                  pytest for model/
matlab/check_gains.m    cross-check K and eigenvalues
rtl/fxp_round_sat.v  rtl/fxp_mul.v  rtl/lqr_core.v  rtl/plant_linear.v
rtl/regfile.v  rtl/tick_gen.v  rtl/lqr_system.v
rtl/uart_rx.v  rtl/uart_tx.v  rtl/uart_bridge.v  rtl/hex7seg.v  rtl/de10lite_top.v
rtl/gen/lqr_params.vh   generated, committed
sim/conftest.py         runner helper build_and_test(toplevel, sources, params, module)
sim/test_*.py           cocotb tests + pytest runner functions
quartus/lqr_fpga.qpf  quartus/lqr_fpga.qsf  quartus/lqr_fpga.sdc  quartus/build.tcl
docs/register_map.md  docs/results/quartus_default.md
.github/workflows/ci.yml
```

---

### Task 1: Python environment and fixed-point helpers

**Files:** Create `requirements.txt`, `model/__init__.py`, `model/fixed.py`, `tests/test_fixed.py`

**Interfaces — Produces:**
- `QFormat(total: int, frac: int)` frozen dataclass; `.min_int`, `.max_int`, `.lsb: float`
- `quantize(x: float, q: QFormat) -> tuple[int, bool]` (round-nearest, saturate; bool = saturated)
- `round_shift(v: int, s: int, mode: str = "nearest") -> int` (`s >= 0`; `"nearest"` or `"trunc"`)
- `saturate(v: int, total: int) -> tuple[int, bool]`
- `to_unsigned(v: int, total: int) -> int` / `from_unsigned(u: int, total: int) -> int` (bit-pattern conversion for RTL I/O)

- [ ] **Step 1: Write failing tests** in `tests/test_fixed.py`:
  - `test_qformat_limits`: `QFormat(18, 14).min_int == -131072`, `.max_int == 131071`, `.lsb == 2**-14`.
  - `test_round_negative_half`: `round_shift(-3, 1) == -1`, `round_shift(-1, 1) == 0`, `round_shift(3, 1) == 2`, `round_shift(-3, 1, "trunc") == -2`.
  - `test_saturate`: `saturate(131072, 18) == (131071, True)`, `saturate(-131073, 18) == (-131072, True)`, `saturate(5, 18) == (5, False)`.
  - `test_quantize`: `quantize(1.0, QFormat(18,14)) == (16384, False)`; `quantize(100.0, QFormat(18,14))[1] is True`.
  - `test_unsigned_roundtrip`: for v in `[-131072, -1, 0, 131071]`, `from_unsigned(to_unsigned(v,18),18) == v`.
- [ ] **Step 2:** `python -m pytest tests/test_fixed.py -v` → FAIL (module missing).
- [ ] **Step 3:** Implement `model/fixed.py`. `requirements.txt`: `numpy`, `scipy`, `control`, `pytest`, `cocotb>=2.0`, `PySide6` excluded until Plan 2.
- [ ] **Step 4:** Re-run → PASS.
- [ ] **Step 5:** Commit `feat(model): fixed-point helpers`.

### Task 2: Plant model and LQR gains (float)

**Files:** Create `model/params.py`, `model/plant.py`, `model/gains.py`, `tests/test_plant.py`, `matlab/check_gains.m`

**Interfaces — Consumes:** none. **Produces:**
- `params.PARAMS: dict` with keys `m, I, L, g, F_max, Ts` and `params.SOURCE: str` (citation URL); `params.Q_DEFAULT: np.ndarray (6×6)`, `params.R_DEFAULT: np.ndarray (2×2)`
- `plant.continuous(p: dict) -> tuple[A (6×6), B (6×2)]` (linearized, deviation thrust)
- `plant.discretize(A, B, Ts) -> tuple[Ad, Bd]` via `scipy.signal.cont2discrete(..., method="zoh")`
- `plant.nonlinear_deriv(x, u, p) -> np.ndarray` (absolute thrusts; used for float reference only)
- `plant.simulate_float(Ad, Bd, K, x0, x_ref, n, u_ff, u_min, u_max, d=None) -> dict(x: (n+1,6), u: (n,2))`
- `gains.design(Ad, Bd, Q, R) -> K (2×6)` via `control.dlqr`

- [ ] **Step 1: Choose parameters.** Pick a published small quadrotor (e.g. a Crazyflie 2.x identification report), map to planar `m, I, L, F_max`, record the URL in `SOURCE`. `Ts = 0.001`. Q/R by Bryson's rule from stated max deviations (document the chosen maxima in a comment).
- [ ] **Step 2: Write failing tests** in `tests/test_plant.py`:
  - `test_hover_equilibrium`: `nonlinear_deriv([0]*6, [m*g/2]*2, p)` ≈ 0 (atol 1e-12).
  - `test_linear_matches_nonlinear_small_angle`: at θ=0.01 rad, linear and nonlinear accelerations agree within 1e-3 relative.
  - `test_closed_loop_stable`: all `abs(eig(Ad - Bd@K)) < 1`.
  - `test_step_settles`: `simulate_float` from `x0=0`, `x_ref=[1,1,0,0,0,0]`, 5 s → `|px-1| < 0.02` and `|pz-1| < 0.02` at end, thrusts within `[0, F_max]` throughout.
- [ ] **Step 3:** Run → FAIL. **Step 4:** Implement. **Step 5:** Run → PASS.
- [ ] **Step 6:** `matlab/check_gains.m` loads the same parameters (hard-coded copy with the same source comment), builds `A,B`, `c2d`, `dlqr`, prints K. Manually compare with Python `K` (max abs diff < 1e-6 · max|K|); record the result as a comment at the bottom of the script.
- [ ] **Step 7:** Commit `feat(model): planar quadrotor plant and LQR gains`.

### Task 3: Formats, bit-exact twin, generator

**Files:** Create `model/formats.py`, `model/twin.py`, `model/gen_params.py`, `tests/test_twin.py`; generate `rtl/gen/lqr_params.vh`, `sim/vectors/default.json`

**Interfaces — Consumes:** Task 1 helpers, Task 2 functions. **Produces:**
- `formats.Formats` dataclass: `W, FS` (state/ref frac), `FK` (gain frac), `FU` (thrust frac), `WP, FP` (plant state), `FA` (Ad frac), `FB` (Bd frac), `mode`. `formats.choose(W: int, WP: int = 32, mode="nearest") -> Formats` picks fraction bits so the largest value seen in the float step + kick scenarios (with 2× headroom) fits; requires `FB + FU <= FA + FP`.
- `twin.Consts` dataclass of integer `K (2×6)`, `Ad (6×6)`, `Bd (6×2)`, `u_ff (2)`, `u_min`, `u_max`; `twin.make_consts(fmt, Ad, Bd, K, p) -> Consts`
- `twin.ctrl_step(x_c: list[int], x_ref: list[int], c: Consts, f: Formats) -> tuple[list[int], int]` (u, sat_flags bitmask: bit0 error sat, bit1 output sat, bit2 clamp active)
- `twin.plant_step(x_p: list[int], u: list[int], d: list[int], c, f) -> tuple[list[int], bool]`
- `twin.plant_to_ctrl(x_p: list[int], f) -> list[int]` (round_shift by `FP−FS`, saturate to `W`)
- `twin.run_loop(x0_p, x_ref, n, c, f, dist: dict[int, list[int]] = {}) -> dict(x_p, x_c, u, flags)` per tick
- `gen_params.main(W=18, WP=32, out_vh=..., out_json=...)` CLI: `python -m model.gen_params --W 18`

Arithmetic order (must equal RTL exactly):
```
e_i   = sat_W(x_c_i − x_ref_i)                       # frac FS
acc_r = Σ_i K_ri · e_i                               # exact, frac FK+FS
v_r   = sat_W(round_shift(acc_r, FK+FS−FU))          # frac FU
u_r   = clamp(sat_W(u_ff_r − v_r), u_min, u_max)
du_j  = u_j − u_ff_j + d_j                           # exact, WP bits
accp_i = Σ_j Ad_ij·x_p_j  +  Σ_j (Bd_ij·du_j) << (FA+FP−FB−FU)
x_p'_i = sat_WP(round_shift(accp_i, FA))
```

- [ ] **Step 1: Write failing tests** in `tests/test_twin.py`:
  - `test_twin_tracks_float`: W=18, step scenario from Task 2, 5 s: max |twin − float| for px, pz < 0.01 m, θ < 0.01 rad.
  - `test_twin_word_length_monotone`: RMS error vs float at W=12 ≥ at W=18 ≥ at W=24 (step scenario).
  - `test_plant_error_below_controller_error`: with float controller + integer plant vs all-float, RMS error is < 10 % of the W=18 twin's RMS error (justifies `WP=32`).
  - `test_formats_fit`: for W in {8, 12, 18, 24}, `choose(W)` satisfies `FB + FU <= FA + FP` and all fraction bits ≥ 0.
  - `test_generator_roundtrip`: `gen_params.main` into tmp dir; parse `.vh` for `` `define LQR_W 18 `` and the JSON's `K` equals `make_consts(...).K`.
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. The `.vh` defines `LQR_W, LQR_FS, LQR_FK, LQR_FU, LQR_WP, LQR_FP, LQR_FA, LQR_FB`, reset values `LQR_K_RESET` (flattened, row-major, element 0 in LSBs), `LQR_UFF`, `LQR_UMIN`, `LQR_UMAX`, and `LQR_AD`, `LQR_BD` flattened constants. JSON holds the same plus the float matrices. **Step 4:** Run → PASS.
- [ ] **Step 5:** Run `python -m model.gen_params --W 18`, commit generated files with `feat(model): bit-exact twin and parameter generator`.

### Task 4: Fixed-point RTL primitives

**Files:** Create `rtl/fxp_round_sat.v`, `rtl/fxp_mul.v`, `sim/conftest.py`, `sim/test_fxp.py`

**Interfaces — Produces:**
- `fxp_round_sat #(IN_W, SHIFT, OUT_W, ROUND=1) (input signed [IN_W-1:0] din, output signed [OUT_W-1:0] dout, output sat)` combinational; `ROUND=1` nearest, `0` trunc.
- `fxp_mul #(WA, WB, LAT=0) (clk, input signed [WA-1:0] a, input signed [WB-1:0] b, output signed [WA+WB-1:0] p)`; `LAT` register stages (0 = combinational).
- `sim/conftest.py`: `build_and_test(toplevel: str, sources: list[str], parameters: dict, test_module: str)` using `get_runner(os.getenv("SIM","icarus"))`, `includes=["rtl/gen"]`, unique `build_dir` per parameter set.

- [ ] **Step 1: Write failing tests** in `sim/test_fxp.py`: cocotb tests drive 2000 random + edge values (`min, -1, 0, 1, max`, negative half-LSB) and compare to `model.fixed.round_shift`/`saturate`/`int product`. Runner functions `test_round_sat_runner` parametrized over `(IN_W, SHIFT, OUT_W, ROUND)` ∈ {(39,14,18,1), (39,14,18,0), (19,4,8,1), (51,20,24,1)}; `test_mul_runner` over `(WA,WB,LAT)` ∈ {(8,8,0), (18,18,0), (24,24,1), (24,24,2)}. Include `test_round_negative_half` as a directed cocotb test.
- [ ] **Step 2:** `python -m pytest sim/test_fxp.py -v` → FAIL. **Step 3:** Implement. **Step 4:** → PASS.
- [ ] **Step 5:** Commit `feat(rtl): fixed-point round/saturate and multiplier`.

### Task 5: `lqr_core`

**Files:** Create `rtl/lqr_core.v`, `sim/test_lqr_core.py`

**Interfaces — Consumes:** `fxp_round_sat`, `fxp_mul`, `twin.ctrl_step`. **Produces:**
```
module lqr_core #(parameter W=18, FS=.., FK=.., FU=.., N_MAC=2, ROUND=1, MUL_LAT=0)
 (input clk, rst, start,
  input  [6*W-1:0]  x_flat, xref_flat,     // element i at [i*W +: W]
  input  [12*W-1:0] k_flat,                // row-major, K[r][i] at [(6*r+i)*W +: W]
  input  [2*W-1:0]  uff_flat,
  input  [W-1:0]    umin, umax,
  output reg busy, done,                   // done = 1-cycle pulse
  output reg [2*W-1:0] u_flat,
  output reg [2:0] flags);                 // same bit meaning as twin
```
`N_MAC` ∈ {1, 2, 3, 6, 12}; each MAC handles a fixed slice of the 12 products; slices summed exactly before rounding.

- [ ] **Step 1: Write failing tests** in `sim/test_lqr_core.py`:
  - `test_matches_twin_random`: 500 random `x, x_ref` (in range and near limits) using generated K; every `u_flat`, `flags` equals `twin.ctrl_step`.
  - `test_error_saturates_at_extremes`: `x_i = −2^(W−1)`, `x_ref_i = max` → flag bit0 set, output equals twin.
  - `test_start_while_busy_ignored`: second `start` during busy does not change result or cycle count; `rst` mid-step → `busy=0`, `u_flat=0`.
  - `test_latency`: cycles from `start` to `done` = `12/N_MAC + MUL_LAT + 2` (document constant in module header if different, and assert that). *Superseded:* Plan 4 Task 3 added a registered balanced adder tree for N_MAC ≥ 6, so the implemented latency is `12/N_MAC + MUL_LAT + 2 + (N_MAC >= 6 ? 1 : 0)`.
  - Runner `test_lqr_core_runner` parametrized over `N_MAC` ∈ {1,2,3,6,12} × `W` ∈ {8,18,24} (formats from `formats.choose(W)`; consts regenerated per W in tmp dir).
- [ ] **Step 2:** Run → FAIL. **Step 3:** Implement. **Step 4:** → PASS.
- [ ] **Step 5:** Commit `feat(rtl): lqr_core with configurable MAC count`.

### Task 6: `plant_linear`

**Files:** Create `rtl/plant_linear.v`, `sim/test_plant_linear.py`

**Interfaces — Produces:**
```
module plant_linear #(parameter W=18, WP=32, FP=.., FA=.., FB=.., FU=.., ROUND=1)
 (input clk, rst, start, load,
  input  [6*WP-1:0] x_init_flat,           // loaded when load=1
  input  [2*W-1:0]  u_flat, uff_flat, d_flat,
  output reg busy, done,
  output [6*WP-1:0] x_flat,
  output reg sat);
```
`Ad`, `Bd` come from `` `LQR_AD``/`` `LQR_BD`` (constants, not bus-loadable). Sequential, one product per cycle is acceptable (exploit zeros in `Ad` only if needed for timing).

- [ ] **Step 1: Failing tests:** `test_matches_twin_random` (300 random states/inputs vs `twin.plant_step`), `test_load_initial_state`, `test_saturates` (state near `WP` limit). Runner over `W` ∈ {8,18,24}.
- [ ] **Step 2–4:** FAIL → implement → PASS.
- [ ] **Step 5:** Commit `feat(rtl): linear planar-quadrotor plant`.

### Task 7: Register file, tick generator, closed-loop system

**Files:** Create `rtl/regfile.v`, `rtl/tick_gen.v`, `rtl/lqr_system.v`, `docs/register_map.md`, `sim/test_lqr_system.py`, `sim/scenarios.py`

**Register map** (8-bit word address, 32-bit data, values sign-extended):

| Addr | Name | Access | Notes |
|---|---|---|---|
| 0x00 | CTRL | RW | bit0 RUN, bit1 STEP (self-clearing, one tick), bit2 SOFT_RESET (self-clearing), bit3 LOAD_X0 |
| 0x01 | STATUS | R/W1C | sticky: bit0 err sat, bit1 out sat, bit2 clamp, bit3 plant sat |
| 0x02 | TICK_COUNT | R | ticks since reset |
| 0x03 | ID | R | `0x4C515201` |
| 0x10–0x1B | K[0..11] | RW | shadowed |
| 0x20–0x25 | XREF[0..5] | RW | shadowed |
| 0x26–0x27 | UFF[0..1] | RW | shadowed |
| 0x28 / 0x29 | UMIN / UMAX | RW | shadowed |
| 0x2A–0x2B | DIST[0..1] | RW | applied for exactly one tick, then cleared |
| 0x2C | COMMIT | W | any write copies shadow → active at next tick boundary |
| 0x30–0x35 | X0[0..5] | RW | plant initial state (WP bits), used by LOAD_X0 |
| 0x38–0x3D | X[0..5] | R | plant state |
| 0x3E–0x3F | U[0..1] | R | last thrusts |

**Interfaces — Produces:**
- `tick_gen #(DIV) (clk, rst, en, output tick)`; `DIV = 50_000` for 1 ms.
- `lqr_system #(W, WP, N_MAC, DIV, ...) (clk, rst, input [7:0] addr, input [31:0] wdata, input we, re, output [31:0] rdata, output tick_done)` — per tick: plant_to_ctrl → `lqr_core` → `plant_linear` → latch.
- `sim/scenarios.py`: `SCENARIOS: dict[str, dict]` with `hover`, `step_x`, `step_z`, `kick`, `kick_saturating`, each `{x0, x_ref, n_ticks, dist: {tick: [d1,d2]}}`; and async helpers `bus_write(dut, addr, val)`, `bus_read(dut, addr) -> int`, `run_scenario(dut, name) -> trace`.

- [ ] **Step 1: Failing tests** in `sim/test_lqr_system.py` (use `STEP` so runs are not real-time):
  - `test_id_and_defaults`: ID reads `0x4C515201`; K reads equal generated reset values.
  - `test_scenario_bit_exact`: parametrized over all `SCENARIOS`; every tick's X, U, STATUS equal `twin.run_loop`.
  - `test_shadow_update_atomic`: write new K and XREF across several bus cycles without COMMIT, step → behaviour unchanged; COMMIT, step → twin with new values matches from that tick.
  - `test_status_w1c`: sticky flag cleared only by writing 1.
  - `test_tick_rate`: with RUN and `DIV=50`, `tick_done` every 50 cycles.
- [ ] **Step 2–4:** FAIL → implement → PASS.
- [ ] **Step 5:** Commit `feat(rtl): closed-loop system with register file`.

### Task 8: Board top with UART bridge

**Files:** Create `rtl/uart_rx.v`, `rtl/uart_tx.v`, `rtl/uart_bridge.v`, `rtl/hex7seg.v`, `rtl/de10lite_top.v`, `sim/test_top.py`

**Protocol** (8N1, 115200 baud, `CLKS_PER_BIT = 434` at 50 MHz): write = `0x57, addr, d3, d2, d1, d0` (big-endian), reply `0x06`; read = `0x52, addr`, reply `d3..d0`. Unknown command byte → ignored.

**Interfaces — Produces:**
- `uart_bridge #(CLKS_PER_BIT) (clk, rst, rx, output tx, output [7:0] addr, output [31:0] wdata, output we, re, input [31:0] rdata)`
- `hex7seg (input [3:0] nib, output [6:0] seg)` (active-low, DE10-Lite)
- `de10lite_top (input MAX10_CLK1_50, input [1:0] KEY, input [9:0] SW, output [9:0] LEDR, output [7:0] HEX0..HEX5, inout [35:0] GPIO)`; `KEY[0]` reset (active low); `SW[2:0]` selects state index shown on HEX (top 24 bits of the value, hex); `LEDR[3:0]` STATUS; `LEDR[9]` heartbeat on tick; UART RX on `GPIO[0]`, TX on `GPIO[1]`. Pin names per the Terasic DE10-Lite manual / System Builder.

- [ ] **Step 1: Failing tests** in `sim/test_top.py` (sim with `CLKS_PER_BIT=8` override): `test_uart_write_read_id` (read ID via serial bytes), `test_uart_write_k_and_commit` (write K[0], COMMIT, read back), `test_unknown_command_ignored`, `test_hex_shows_selected_state`.
- [ ] **Step 2–4:** FAIL → implement → PASS.
- [ ] **Step 5:** Commit `feat(rtl): DE10-Lite top with UART host bridge`.

### Task 9: Quartus project and default build

**Files:** Create `quartus/lqr_fpga.qpf`, `quartus/lqr_fpga.qsf`, `quartus/lqr_fpga.sdc`, `quartus/build.tcl`, `docs/results/quartus_default.md`

- [ ] **Step 1:** `.qsf`: family `MAX 10`, device `10M50DAF484C7G`, top `de10lite_top`, Verilog files from `rtl/`, search path `rtl/gen`, DE10-Lite pin assignments and I/O standard `3.3-V LVTTL`. `.sdc`: `create_clock -name clk50 -period 20.000 [get_ports MAX10_CLK1_50]`, `derive_clock_uncertainty`, false paths on async inputs (`KEY`, `SW`, UART RX).
- [ ] **Step 2:** `build.tcl` runs analysis & synthesis, fitter, assembler, timing analyzer. Run on Windows: `quartus_sh -t quartus/build.tcl` (from repo root).
- [ ] **Step 3:** Verify: Timing Analyzer slow-corner setup slack ≥ 0 for `clk50`; no unconstrained paths; Fitter reports nonzero embedded multipliers (logic not optimized away). If slack < 0, set `MUL_LAT=1` and re-run; record what was needed.
- [ ] **Step 4:** Write `docs/results/quartus_default.md`: Quartus version, worst setup/hold slack, Fmax, LEs, registers, embedded multiplier 9-bit elements, memory bits, as copied from the reports.
- [ ] **Step 5:** Commit `build: Quartus project for DE10-Lite`.

### Task 10: CI

**Files:** Create `.github/workflows/ci.yml`, update `README.md`

- [ ] **Step 1:** Workflow on push/PR: Ubuntu, install `iverilog` via apt, Python 3.11, `pip install -r requirements.txt`, run `python -m model.gen_params --W 18` then `git diff --exit-code rtl/gen` (generated files committed and current), then `python -m pytest tests sim -v`.
- [ ] **Step 2:** README: what the project is, WSL setup (`sudo apt install iverilog`, venv, pip), how to run tests, how to build in Quartus, link to the spec and register map.
- [ ] **Step 3:** Push; verify the workflow passes on GitHub.
- [ ] **Step 4:** Commit `ci: model and RTL tests`.

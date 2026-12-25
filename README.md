# Fixed-Point LQR Controller on FPGA

[![CI](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml/badge.svg)](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml)
![Verilog-2001](https://img.shields.io/badge/RTL-Verilog--2001-blue)
![Target](https://img.shields.io/badge/target-DE10--Lite%20%C2%B7%20MAX%2010%2010M50-0071c5)
![Quartus](https://img.shields.io/badge/Quartus%20Prime-25.1std%20Lite-0071c5)
![Python](https://img.shields.io/badge/python-3.11-3776ab)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

A discrete-time **LQR flight controller for a planar quadrotor**, written in synthesizable fixed-point Verilog for the Terasic DE10-Lite (Intel MAX 10 `10M50DAF484C7G`, 50 MHz). The controller and a simulated plant are closed in a loop **on the chip**. A Python twin reproduces the RTL arithmetic **bit for bit**, a desktop HMI flies the drone live on that twin and replays any flight through the real Verilog, and a 17-point word-length study plus a 48-build Quartus sweep measure what the fixed-point and hardware choices cost.

**Design rationale:** the equations, tuning, architectural decisions and verification evidence behind each choice are in [docs/DESIGN_RATIONALE.md](docs/DESIGN_RATIONALE.md).

**Paper:** [Where the Bits Go: Fixed-Point Error in an FPGA LQR Controller for a Planar Quadrotor](docs/paper/main.pdf) (9 pages) writes up the word-length and fixed-point effects studies.

**Verification evidence:** a generated report with plots for every kind of case (both plants, every word length, rounding modes, N_MAC × MUL_LAT, run-time retuning, saturation and angle-wrap edge cases, overrun, injected faults, HMI) is in [docs/verification/README.md](docs/verification/README.md).

![HMI: the drone after a 1 m / 0.8 m step and a thrust kick, with the Verilog replay overlaid (magenta) and a 5000-of-5000-tick bit-exact check](docs/img/hmi_live.png)

*The HMI after a step to (1.0 m, 0.8 m) and a 0.2 N push at t = 3 s. Magenta dots are the Verilog replayed through cocotb; the panel at bottom right reports 5000 of 5000 ticks bit-exact against the twin (W = 18, controller and plant both round-to-nearest, N_MAC = 2, MUL_LAT = 0).*

## Highlights

| | Result | Source |
| --- | --- | --- |
| **Timing** | Default build meets the 50 MHz board clock: setup slack **+1.074 ns**, **Fmax 52.84 MHz** (slow 1200 mV 85 °C), 0 unconstrained paths | [quartus_default.md](docs/results/quartus_default.md) |
| **Area** | **5,391 / 49,760 LEs (11 %)**, 2,399 registers, **12 / 288** 9-bit multipliers (4 %), 0 memory bits | [quartus_default.md](docs/results/quartus_default.md) |
| **Throughput** | One control tick (controller + plant update) takes **61 clock cycles = 1.22 µs**, inside a 1 ms sample period | [register_map.md](docs/register_map.md) |
| **Design space** | **48 full Quartus compiles** over W ∈ {8, 12, 16, 18, 20, 24} × N_MAC ∈ {2, 12} × plant ∈ {linear, nonlinear} × MUL_LAT ∈ {0, 2}, plus 24 more after the nonlinear plant was pipelined; every current configuration meets 50 MHz | [quartus_sweep.md](docs/results/quartus_sweep.md) |
| **Verification** | Closed-loop RTL **equals the Python twin on every tick** in 99 of 99 co-simulation cases (**250,500 ticks**, W = 8 … 24, both plants, every rounding and N_MAC × MUL_LAT setting, run-time retuning, edge cases), and the checker **catches 3 of 3 injected faults** (two of them a single LSB in one constant) | [verification report](docs/verification/README.md) |
| **Word length** | Error falls **2.1–2.4× per added bit** with round-to-nearest; the loop settles from **W = 9–11** (round-to-nearest); at the default **W = 18** the worst RMS position error vs float is **5.0 × 10⁻⁵ m** | [fxp_study.md](docs/results/fxp_study.md) |
| **Fixed-point effects** | The **state quantizer** is the main error source; gain quantization moves no pole by more than 0.014; truncation's extra error is a **DC bias predicted within 10 %** at every W; the white-noise round-off model is **9.5× optimistic at W = 12** because the 1 kHz loop's position errors are correlated tick to tick | [fxp_effects.md](docs/results/fxp_effects.md) |

## Contents

- [My role](#my-role)
- [What it does](#what-it-does)
- [Architecture](#architecture)
- [Results](#results): [Quartus](#quartus-default-build) · [configuration sweep](#configuration-sweep-48-builds) · [word-length study](#word-length-study) · [fixed-point effects](#fixed-point-effects-study)
- [Desktop HMI](#desktop-hmi)
- [Board demo](#board-demo)
- [Getting started](#getting-started)
- [Repository layout](#repository-layout)
- [Documentation](#documentation)
- [License](#license)

## My role

I directed this project: I set the requirements and constraints, had final say on the design, and am responsible for the result. I set the target (a fixed-point LQR in Verilog for the DE10-Lite), the simulated plant and the HMI, approved the architecture before implementation, and required checks in both Quartus and MATLAB. Claude wrote the code and documentation under my direction and proposed most of the detailed design choices. I made the final call on what went in. Details: [AI_USE.md](AI_USE.md).

## What it does

The plant is a planar (x–z) quadrotor with two rotors: states `x = [px, pz, θ, vx, vz, ω]`, inputs `u = [F1, F2]`. Its physical parameters come from the Bitcraze Crazyflie 2.0 (mass 27 g, roll inertia 1.66 × 10⁻⁵ kg·m², 0.319 N peak thrust per planar rotor, thrust-to-weight 2.4), each value cited in [`model/params.py`](model/params.py).

The gains `K` come from a discrete LQR (`dlqr`) on the PC, with Bryson's-rule weights and a 1 ms sample period, and are cross-checked in MATLAB ([`matlab/check_gains.m`](matlab/check_gains.m)). On the FPGA, every tick computes

```
u = clamp( u_ff − K · sat(x − x_ref),  0,  F_max )
```

and then advances the plant one step with that thrust. There is no physical board or drone in this project: "done" means the design simulates correctly, matches its bit-exact reference, and compiles and meets timing in Quartus for the real device. The top level still drives real DE10-Lite pins (7-segment displays, LEDs, switches and a UART register bridge), so nothing is optimised away and the design is ready for a board.

**Design choices**

- **Parameterised fixed point.** Signed two's-complement, controller word length W = 8 … 24 (default 18, one embedded multiplier per product). Each signal class (state, gain, thrust) gets its own Q format, chosen by a range analysis in [`model/formats.py`](model/formats.py) and emitted into [`rtl/gen/lqr_params.vh`](rtl/gen/lqr_params.vh). Products are accumulated exactly, then rounded (nearest or truncate) and saturated, with sticky saturation flags.
- **Wider plant.** The on-chip plant uses 32-bit words, so the study measures controller error, not plant error: plant-only error is at most 3.4 % of the W = 18 controller error ([fxp_study.md](docs/results/fxp_study.md), finding 8).
- **Two plants, one interface.** `PLANT=0` is the ZOH-discretised linear model; `PLANT=1` is the nonlinear model with a CORDIC sin/cos, which shows where LQR's linear assumption breaks.
- **Area/latency knobs.** `N_MAC` (1, 2, 3, 6 or 12 multiply-accumulate units, with a pipelined adder tree from 6 up) and `MUL_LAT` (0 or 2 multiplier pipeline stages). Results are bit-identical for every setting; only cycle counts change.

## Architecture

```mermaid
flowchart LR
    host["Host / cocotb<br/>(UART bridge on the board)"] <-->|32-bit register bus| rf
    subgraph sys["lqr_system: one control tick every Ts = 1 ms"]
        rf["regfile<br/>K, x_ref, u_ff, limits,<br/>disturbance, status"]
        core["lqr_core<br/>e = sat(x − x_ref)<br/>u = clamp(u_ff − K·e)<br/>N_MAC MACs"]
        plant["plant_linear (PLANT=0)<br/>or plant_nonlinear + CORDIC (PLANT=1)<br/>32-bit state"]
        tick["tick_gen + sequencer"]
        rf --> core
        core -- "u (thrust)" --> plant
        plant -- "x[k+1]" --> core
        tick -.-> core
        tick -.-> plant
    end
    sys --> pins["de10lite_top<br/>HEX0–5, LEDR, SW, KEY"]
```

| Module | Role |
| --- | --- |
| [`rtl/lqr_core.v`](rtl/lqr_core.v) | Error, gain multiply-accumulate (N_MAC units, adder tree for N_MAC ≥ 6), feed-forward, round, saturate, clamp |
| [`rtl/plant_linear.v`](rtl/plant_linear.v) | `x[k+1] = Ad·x[k] + Bd·(u − u_ff + d)` at 32 bits |
| [`rtl/plant_nonlinear.v`](rtl/plant_nonlinear.v), [`rtl/cordic_sincos.v`](rtl/cordic_sincos.v) | Nonlinear planar-quadrotor dynamics with absolute thrust and CORDIC sin/cos of the pitch angle |
| [`rtl/fxp_mul.v`](rtl/fxp_mul.v), [`rtl/fxp_round_sat.v`](rtl/fxp_round_sat.v) | Optionally pipelined multiplier; round-to-nearest / truncate and saturate |
| [`rtl/lqr_system.v`](rtl/lqr_system.v), [`rtl/regfile.v`](rtl/regfile.v), [`rtl/tick_gen.v`](rtl/tick_gen.v) | Sequencer, shadowed register file with atomic commit, sample-period divider |
| [`rtl/de10lite_top.v`](rtl/de10lite_top.v), [`rtl/uart_bridge.v`](rtl/uart_bridge.v) | Board top level: 7-segment readout of a selected state, status LEDs, UART host bridge |
| [`rtl/demo/`](rtl/demo/) | Stand-alone board demo around the same `lqr_system`: switch control, VGA picture, decimal display ([guide](docs/bring_up.md)) |

**One control tick in simulation** (linear plant, default build): the controller takes 8 cycles, the plant 49, the whole tick 60 after it is accepted. All 20 waveforms, from a UART byte to a 5 s flight, are in [docs/waveforms.md](docs/waveforms.md).

![One control tick, linear plant](docs/img/waves/tick_sequence.svg)

The register map is in [docs/register_map.md](docs/register_map.md) and the full design rationale in the [architecture spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md).

## Results

All Quartus numbers come from Quartus Prime 25.1std.0 Lite (Build 1129) on my PC; all word-length numbers come from `scripts/fxp_study.py`, and all fixed-point effects numbers from `scripts/fxp_effects.py`. Each table below links to the full report.

### Quartus default build

Defaults: W = 18, N_MAC = 2, MUL_LAT = 0, linear plant. Full report: [docs/results/quartus_default.md](docs/results/quartus_default.md).

| Metric | Value |
| --- | --- |
| Worst setup slack, clk50, slow 1200 mV 85 °C | **+1.074 ns** (TNS 0.000) |
| Fmax, slow 85 °C | **52.84 MHz** |
| Worst hold slack | +0.147 ns (fast 0 °C) |
| Unconstrained paths | 0 |
| Logic elements | 5,391 / 49,760 (11 %) |
| Registers | 2,399 |
| Embedded 9-bit multipliers | 12 / 288 (4 %) |
| Memory bits | 0 |

The 45 compiler warnings were reviewed one by one in the report; none affects function or timing.

### Configuration sweep (48 builds)

[`scripts/quartus_sweep.py`](scripts/quartus_sweep.py) compiles each configuration in its own directory and parses the fit and timing summaries. Full table: [docs/results/quartus_sweep.md](docs/results/quartus_sweep.md) ([CSV](docs/results/quartus_sweep.csv)).

| Configuration | Builds | 50 MHz | Worst setup slack (slow 85 °C) | Fmax (slow 85 °C) |
| --- | --- | --- | --- | --- |
| Linear plant, MUL_LAT = 0 | 12 | all met | +0.631 to +1.296 ns | 51.63 to 53.46 MHz |
| Linear plant, MUL_LAT = 2 | 12 | all met | +3.248 to +7.189 ns | 59.69 to 78.06 MHz |
| Nonlinear plant, MUL_LAT = 0 | 12 | **all fail** | −13.138 to −10.362 ns | 30.18 to 32.94 MHz |
| Nonlinear plant, MUL_LAT = 2 | 12 | all met | +2.954 to +5.232 ns | 58.66 to 67.71 MHz |
| **Pipelined nonlinear plant, MUL_LAT = 0** | 12 | **all met** | +0.831 to +4.554 ns | 52.17 to 64.74 MHz |
| **Pipelined nonlinear plant, MUL_LAT = 2** | 12 | **all met** | +3.030 to +5.099 ns | 58.93 to 67.11 MHz |

What the sweep shows:

- **The nonlinear plant needed pipelining, and now has it.** In this sweep (run before the change) its worst path at MUL_LAT = 0 was the plant's state-update multiply-round-add-saturate chain (`dvz_r` → `xn0_r` inside `plant_nonlinear`, −11.74 ns for W = 18, N_MAC = 2); the CORDIC was not on it, and MUL_LAT = 2 fixed it (W = 18, N_MAC = 2: 6,769 LEs, +4.488 ns, 64.47 MHz). `plant_nonlinear` now runs its products through its own fixed 4-stage pipeline (operand select, multiply, round-shift, post-op + saturate), with independent products overlapped, so it no longer depends on MUL_LAT. A plant step takes n_w + NC + 15 cycles (42 at most), still bit-exact with the twin. Recompiled on 2026-12-21 (24 builds, last two rows above): **every nonlinear build now meets 50 MHz, at MUL_LAT = 0 too**, and the worst path moved out of the plant into the controller's MAC. Default nonlinear build (W = 18, N_MAC = 2, MUL_LAT = 0): 6,856 LEs, +1.884 ns, 55.20 MHz. Details: [quartus_sweep.md](docs/results/quartus_sweep.md#pipelined-nonlinear-plant-2026-12-21).
- **Area scales with W and N_MAC.** On the current RTL (linear builds and pipelined nonlinear builds), logic elements range from 3,039 (W = 8, N_MAC = 2, linear) to 9,809 (W = 24, N_MAC = 12, nonlinear, MUL_LAT = 2), at most 20 % of the device. Twelve MACs instead of two cost 584 to 1,646 more LEs.
- **Multiplier use steps at W = 20.** Above 18 bits a product spans more embedded multipliers: 12 → 22 nine-bit elements at N_MAC = 2, and 32 → 92 at N_MAC = 12.
- **Hold is met in all 48 builds** (worst +0.140 ns; the 24 later builds record setup slack only), and no configuration uses memory bits.

### Word-length study

[`model/study.py`](model/study.py) runs the fixed-point closed loop (W = 8 … 24, nearest or truncate) against the float closed loop of the same plant: 2 plants × 2 rounding modes × 17 word lengths × 5 scenarios, 4,000 ticks each. Full report with every table: [docs/results/fxp_study.md](docs/results/fxp_study.md).

![RMS position error vs controller word length, per scenario](docs/results/fxp_study/rms_pos_vs_W.png)

| Finding | Evidence |
| --- | --- |
| **The Verilog is the twin.** Closed-loop RTL matched the bit-exact twin on every tick for W = 8 … 24 with both plants, so every number here also describes the hardware. | RTL sweep: 34 passed |
| **Error at least halves per bit.** Fitted over W = 8 … 20, RMS position error falls 2.1–2.4× per added bit with round-to-nearest and 1.8–2.0× with truncation ([paper](docs/paper/main.pdf), Section VI). | linear hover_offset: 1.9 × 10⁻³ m at W = 12, 9.2 × 10⁻⁴ at W = 13, 4.3 × 10⁻⁴ at W = 14 |
| **Truncation costs about 3 bits at W = 18.** There it gives about 10× the error of round-to-nearest in hover_offset and 6.1× (2.6 bits) averaged over all scenarios; the cost grows with W, from 1.6 bits at W = 12 to 3.6 at W = 20. It also raises the minimum converging W to 11 in every scenario. | 1.04 × 10⁻⁴ m vs 1.06 × 10⁻⁵ m |
| **Minimum word length.** The loop settles within 2 cm / 0.02 rad from W = 9–11 on the linear plant and from W = 10 on the nonlinear plant (round-to-nearest). | "Minimum converging W" table |
| **No word length destabilised the loop.** Every run stayed bounded down to W = 8; below the minimum W the loop sits in a small fixed-point limit cycle instead of settling. | steady-state θ RMS 0.037 rad at W = 8 vs 3.8 × 10⁻⁵ rad at W = 18 (linear) |
| **W = 18 has large margin.** Its worst RMS position error over the converging scenarios is 5.0 × 10⁻⁵ m. | nonlinear kick, W = 18 |
| **A 3 m step breaks LQR, not the fixed point.** On the nonlinear plant the *float* LQR loop itself flips the drone, which is the limit of a controller designed on a linearised model. | float max \|state\| 71.9 |

Not covered yet: resource use per word length beyond the six widths in the Quartus sweep. Fraction-bit choices other than the range-analysis default are covered by the fixed-point effects study below (E5).

### Fixed-point effects study

[`model/fxp_effects.py`](model/fxp_effects.py) explains the word-length curve with five experiments: which of the three controller quantizers causes the error (E1), what quantizing the gains does to the closed-loop poles (E2), whether the textbook round-off noise model (Widrow and Kollár, *Quantization Noise*, Cambridge University Press 2008, ch. 17) predicts the error (E3), what the loop does at rest (E4), and whether the fraction bits are well placed (E5). The report is generated in full, findings included, by `scripts/fxp_effects.py`: [docs/results/fxp_effects.md](docs/results/fxp_effects.md).

![Error of each controller quantizer alone vs W](docs/results/fxp_effects/e1_error_sources.png)

| Finding | Evidence |
| --- | --- |
| **The state quantizer dominates.** Switched on alone, the measured-state rounding (FS) gives at least 2× the error of either other quantizer in 44 of 68 (W, scenario) points with round-to-nearest, and in 20 of 20 for W = 8 … 12. | E1 tables, `e1_error_sources.png` |
| **Gain quantization does not limit W.** Quantized gains move no closed-loop pole by more than 0.014 (W = 8) and cost at most 0.14 % in LQR cost. | E2 table |
| **Truncation's extra error is a bias, and it is predictable.** Mean error −q/2 per quantizer, pushed through the closed loop, predicts the measured pz offset within 10 % at every W (W = 18: 1.15 × 10⁻⁴ m predicted vs 1.16 × 10⁻⁴ m measured). | E3 tables |
| **The white-noise model is optimistic at 1 kHz.** The size of each rounding error is right (0.98–1.01 × q/√12), but position errors are correlated tick to tick (lag-1 0.99 at W = 12, 0.63 at W = 18), so the measured error is 9.5× the prediction at W = 12 and 1.33× at W = 18. | E3 tables, columns `lag1 px`, `move px` |
| **At rest the loop parks within about one LSB.** With truncation pz stops exactly one state LSB off (32 of 34 cases); with round-to-nearest θ oscillates 0.90–1.47 LSB peak-to-peak with a 0.5–1.0 s period. | E4 tables, `e4_limit_cycle_W12.png` |
| **The range analysis spends its headroom well.** At W = 18 one more thrust fraction bit gains only 1.05×, and one more state fraction bit already clips the state in the tested scenarios; the extra-bit builds match the twin in the RTL too. | E5 table; `sim/test_effects_rtl.py`: 48 passed, 12 skipped (constants do not fit) |

## Desktop HMI

`python -m hmi` opens a PySide6 + pyqtgraph app that flies the drone on the bit-exact twin at up to 4× real time, with a float "ghost" drone and a live |fixed − float| error plot.

- **Fly it:** click the view to set a target, push or gust the drone with thrust kicks, pause, reset.
- **Retune it:** five log sliders scale the Bryson's-rule Q and R; `K` is recomputed with `dlqr`, and a retune that cannot work is refused with the reason.
- **Change the arithmetic:** word length 8–24 bits and nearest/truncate rounding, set separately for the controller and the plant, with the resulting Q formats and saturation lamps (the same bits as the RTL `STATUS` register).
- **Check the hardware:** *Run in RTL* replays the last 1–30 s through the Verilog with cocotb and Icarus, overlays the RTL traces and compares them tick by tick with the twin.
- **Export:** every tick to CSV, with the formats of each segment.

User guide: [docs/hmi.md](docs/hmi.md).

## Board demo

A second Quartus project, `quartus/lqr_demo`, turns a DE10-Lite into a stand-alone demo: the drone flies on a VGA monitor, the switches set its target, a key kicks it, and one switch turns the controller off to show what it does. `scripts/board_link.py selftest` steps a flight on the board over a serial link and compares it with the Python twin, integer for integer.

![VGA picture of the board demo, drawn by the Verilog in simulation](docs/img/demo_vga_flight.png)

It has not run on a board yet. It is simulated (flights equal the twin on every tick, VGA frames equal a reference on every pixel) and compiled with timing met. Pins, wiring and the step-by-step bring-up are in [docs/bring_up.md](docs/bring_up.md).

## Getting started

Python, cocotb and Icarus run on Linux (WSL on Windows works); Quartus runs on Windows.

```bash
sudo apt install iverilog python3-venv
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
pip install -r requirements-hmi.txt      # HMI
pip install -r requirements-study.txt    # word-length study plots
```

**Run the tests** (Python model, HMI and cocotb RTL tests; CI runs the same command on Ubuntu 24.04, Python 3.11):

```bash
python -m pytest tests sim -q -n auto
```

**Regenerate the verification evidence** (104 co-simulation cases RTL vs twin vs float, both pytest suites and the HMI screenshots; about 9 minutes on 4 cores; writes [docs/verification/](docs/verification/README.md)):

```bash
python scripts/verification_evidence.py --jobs 4 --pytest --hmi
```

The simulator is chosen with `SIM` (default `icarus`). Each fixed-point setting gets its own folder: generated headers go to `sim/sim_build_lqr_gen_W<W>_WP<WP>_<mode>_<pmode>/` and cocotb build directories are keyed on the HDL parameters and headers, so settings and parallel runs never collide.

**Redraw the waveforms** (about 10 seconds; checks the cycle counts first; `--vcd DIR` keeps the VCD files for a waveform viewer):

```bash
python scripts/waveforms.py
```

**Fly the drone:**

```bash
python -m hmi
```

**Regenerate parameters** for another word length (the committed files must stay the W = 18 output; CI checks this with `scripts/check_generated.py`):

```bash
python -m model.gen_params --W 18                                                     # committed default
python -m model.gen_params --W 14 --out-vh /tmp/lqr_params.vh --out-json /tmp/default.json
```

Options: `--WP` (plant word length, default 32), `--mode nearest|trunc` (controller rounding), `--pmode` (plant rounding).

**Reproduce the word-length study:**

```bash
python scripts/fxp_study.py --jobs 4 --rtl --out docs/results/fxp_study
python scripts/fxp_study.py --jobs 4 --WP 24 32 --pmode nearest trunc --out /tmp/fxp_study   # other plant settings
```

The word-length study holds the plant setting fixed and sweeps the controller. `--WP` (plant word length, default 32) and `--pmode` (plant rounding, default nearest) each take one or more values; every (WP, pmode) pair is a separate sweep with its own output folder and report. The default setting writes `<out>/` and `<out>.md`; any other writes `<out>_WP<WP>_plant-<pmode>/` and `<out>_WP<WP>_plant-<pmode>.md`. W values above WP − 2 are skipped for that setting, since the plant must be at least 2 bits wider than the controller.

**Reproduce the fixed-point effects study** (reads the word-length study's `results.csv` for its twin comparison; `--rtl` also runs `sim/test_effects_rtl.py`):

```bash
python scripts/fxp_effects.py --jobs 4 --rtl
```

**Build in Quartus** (Windows, Quartus Prime Lite with MAX 10 support), from a Quartus command shell:

```bat
cd quartus
quartus_sh -t build.tcl
```

**Sweep configurations** (each entry is a full compile):

```bat
python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 --mul-lat 0 2
```

Build-time parameters of `de10lite_top`: `PLANT` (0 linear, 1 nonlinear), `N_MAC`, `MUL_LAT` (controller multipliers; the nonlinear plant has its own fixed pipeline). See [quartus/README.md](quartus/README.md).

## Repository layout

| Path | Contents |
| --- | --- |
| [`rtl/`](rtl/) | Synthesizable Verilog-2001; `rtl/gen/lqr_params.vh` is generated (W = 18) |
| [`model/`](model/) | Physical parameters with citations, Q-format range analysis, bit-exact twins (`twin.py`, `twin_nl.py`), float nonlinear model, word-length study, fixed-point effects study, parameter generator |
| [`sim/`](sim/) | cocotb RTL tests (bit-exact against the twin), plain-Verilog testbenches for the board demo and the waveforms, generated vectors |
| [`tests/`](tests/) | pytest tests of the model, studies, HMI, board link, demo flights and Quartus files, and checks that the paper numbers and waveforms are current |
| [`hmi/`](hmi/) | Desktop HMI: engine on the twin, drone view, plots, controls, RTL replay |
| [`scripts/`](scripts/) | Word-length and fixed-point effects study drivers, Quartus sweep, generated-file check, verification evidence report, waveforms, demo screenshots, board link and self-test, paper numbers and figures |
| [`quartus/`](quartus/) | DE10-Lite projects (`lqr_fpga`, and the board demo `lqr_demo`): `.qsf` with cited pin assignments, `.sdc`, batch build scripts |
| [`matlab/`](matlab/) | MATLAB cross-check of the gains |
| [`docs/`](docs/) | Design rationale, results, verification report, waveforms, paper, register map, HMI and board guides, design spec and implementation plans |

## Documentation

- [Design rationale](docs/DESIGN_RATIONALE.md): equations, tuning, design decisions, edge cases
- [Architecture design spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md)
- [Register map](docs/register_map.md)
- [Waveforms](docs/waveforms.md) of every block, drawn from RTL simulation (generated by `scripts/waveforms.py`)
- [HMI user guide](docs/hmi.md)
- [Paper](docs/paper/main.pdf) on the fixed-point studies ([source and rebuild steps](docs/paper/README.md), numbers and figures generated by `scripts/paper_assets.py`)
- [DE10-Lite demo and bring-up guide](docs/bring_up.md)
- [Quartus projects](quartus/README.md): how to build, what to check, configuration sweep
- [Verification evidence](docs/verification/README.md) (generated by `scripts/verification_evidence.py`)
- Results: [Quartus default build](docs/results/quartus_default.md) · [Quartus sweep](docs/results/quartus_sweep.md) · [word-length study](docs/results/fxp_study.md) · [fixed-point effects study](docs/results/fxp_effects.md)
- Implementation plans: [1 core and closed loop](docs/superpowers/plans/2026-12-11-lqr-core-and-closed-loop.md) · [2 HMI live mode](docs/superpowers/plans/2026-12-11-hmi-live-mode.md) · [3 HMI RTL mode](docs/superpowers/plans/2026-12-11-hmi-rtl-mode.md) · [4 nonlinear plant and word-length study](docs/superpowers/plans/2026-12-11-nonlinear-plant-and-fxp-study.md)
- [AI use and my role](AI_USE.md)

## License

Released under the [MIT License](LICENSE), copyright (c) 2026 Ayad Saher. The tools and Python packages the project uses (Quartus, Icarus Verilog, PySide6 and the others in the `requirements*.txt` files) are installed separately and keep their own licenses.

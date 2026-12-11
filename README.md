# Fixed-Point LQR Controller on FPGA

[![CI](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml/badge.svg)](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml)

A fixed-point LQR controller for a planar quadrotor, written in Verilog-2001 for the Terasic DE10-Lite (MAX 10, `10M50DAF484C7G`, 50 MHz). The controller and a discrete-time plant model run together on the chip, closing the loop on-chip. A Python model is a bit-exact twin of the RTL, so the hardware can be checked against it sample by sample. This is a portfolio project.

## Status

Plan 1 of 4 (core and closed loop): the parameterised LQR core, the on-chip linear plant, the closed-loop system, a UART register bridge and a DE10-Lite top level, with Python model, pytest tests and cocotb RTL tests. The default build compiles in Quartus Prime 25.1std Lite for the DE10-Lite and meets the 50 MHz clock (setup slack +1.074 ns, Fmax 52.84 MHz, 5,391 logic elements, 12 of 288 9-bit multipliers); see [docs/results/quartus_default.md](docs/results/quartus_default.md). Plan 2 of 4 (HMI live mode): a desktop HMI (`python -m hmi`) flies the drone on the bit-exact twin with click-to-set targets, kicks, Q/R retuning (formats follow the gains), word-length and rounding selectors and CSV export; see [docs/hmi.md](docs/hmi.md). Plan 3 of 4 (HMI RTL mode): *Run in RTL* replays the recent flight through the Verilog with cocotb, overlays the RTL traces and checks them tick by tick against the twin.

Plan 4 of 4 (nonlinear plant and word-length study): a nonlinear plant with a CORDIC sin/cos, selectable at build time; independent plant and controller rounding; a pipelined adder tree in the core; parallel-safe cocotb tests; the fixed-point word-length study with results in [docs/results/fxp_study.md](docs/results/fxp_study.md); and a Quartus configuration sweep script.

## Layout

| Path | Contents |
| --- | --- |
| `model/` | Python model: physical parameters (`params.py`), fixed-point formats, bit-exact twin (`twin.py`), float nonlinear plant (`nonlinear.py`), nonlinear integer twin with CORDIC (`twin_nl.py`), word-length study (`study.py`), parameter generator (`gen_params.py`) |
| `scripts/` | `check_generated.py`, `fxp_study.py` (word-length study driver), `quartus_sweep.py` (Quartus configuration sweep) |
| `rtl/` | Verilog-2001 sources; `rtl/gen/lqr_params.vh` is generated (W=18) |
| `tests/` | pytest tests of the model and project files |
| `sim/` | cocotb RTL tests with pytest runners; `sim/vectors/` holds generated vectors |
| `quartus/` | Quartus project for the DE10-Lite (see `quartus/README.md`) |
| `docs/` | Register map, results (`docs/results/`), design spec, implementation plans, HMI guide (`hmi.md`) |
| `matlab/` | MATLAB reference scripts |
| `hmi/` | Desktop HMI (PySide6 + pyqtgraph): engine on the twin, drone view, plots, controls |

Documents: [design spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md), implementation plans [1](docs/superpowers/plans/2026-12-11-lqr-core-and-closed-loop.md), [2](docs/superpowers/plans/2026-12-11-hmi-live-mode.md), [3](docs/superpowers/plans/2026-12-11-hmi-rtl-mode.md) and [4](docs/superpowers/plans/2026-12-11-nonlinear-plant-and-fxp-study.md), [HMI guide](docs/hmi.md), [register map](docs/register_map.md).

## Setup (WSL, Ubuntu)

    sudo apt install iverilog python3-venv
    python3 -m venv .venv
    . .venv/bin/activate
    pip install -r requirements.txt
    pip install -r requirements-hmi.txt     # for the HMI only

Python, cocotb and Icarus run in WSL; Quartus runs on Windows.

## Run the tests

    python -m pytest tests sim -v

or, in parallel (CI runs `python -m pytest tests sim -v -n auto`):

    python -m pytest tests sim -q -n auto

The cocotb build directories are keyed on the generator arguments, so parallel runs do not collide. The simulator is chosen by the `SIM` environment variable (default `icarus`). CI runs the same command on GitHub Actions (Ubuntu 24.04, Python 3.11), after checking that the committed generated files are current.

## Regenerate parameters

    python -m model.gen_params --W 18

writes `rtl/gen/lqr_params.vh` and `sim/vectors/default.json`. Options: `--WP` (plant word length, default 32), `--mode nearest|trunc`, `--out-vh`, `--out-json`. W is supported from 8 to 24. For another word length, write to a scratch path so the committed W=18 files stay unchanged:

    python -m model.gen_params --W 14 --out-vh /tmp/lqr_params.vh --out-json /tmp/default.json

The committed files must be the W=18 output; CI checks this with `python scripts/check_generated.py` (exact match for the header and all integer constants, a 1e-9 relative tolerance for the reference float matrices, which differ in the last digits between numpy/scipy versions).

## Nonlinear plant

`lqr_system` and `de10lite_top` take a build-time parameter `PLANT`: `0` (default) is the linear plant (`rtl/plant_linear.v`), `1` is the nonlinear planar quadrotor (`rtl/plant_nonlinear.v`, with `rtl/cordic_sincos.v` for sin and cos of the pitch angle). The nonlinear plant uses absolute thrust F = u + d (same ports as the linear plant; `uhover_flat` is unused) and a constant-acceleration step per tick. The float reference is `model/nonlinear.py` and the bit-exact integer twin is `model/twin_nl.py`; the RTL matches the twin bit for bit (`sim/test_cordic.py`, `sim/test_plant_nonlinear.py`, `sim/test_lqr_system_nl.py`). The default build (`PLANT=0`) keeps its cycle timing.

Controller rounding (`ROUND`, `--mode`) and plant rounding (`PROUND`, `--pmode`) are independent and both default to nearest. For `lqr_core` with `N_MAC >= 6` the sum of products uses a pipelined balanced adder tree (one extra cycle).

## Word-length study

`model/study.py` compares the fixed-point controller (word length W = 8 to 24, nearest or trunc rounding) with the float controller on the linear and the nonlinear plant. `scripts/fxp_study.py` runs the grid and writes tables, plots and `results.csv`. It needs matplotlib:

    pip install -r requirements-study.txt
    python scripts/fxp_study.py --jobs 4 --rtl --out docs/results/fxp_study

Options: `--W`, `--modes`, `--plants` restrict the grid; `--rtl` also runs the RTL bit-exactness sweep (pytest, `sim/test_study_rtl.py`). Output goes to `docs/results/fxp_study/` (`results.csv`, `baseline.csv`, plots) and `docs/results/fxp_study.md`. The findings text in that file lives between the `FINDINGS` markers and is written by hand; re-runs preserve it. Results: [docs/results/fxp_study.md](docs/results/fxp_study.md).

## Build in Quartus

See [quartus/README.md](quartus/README.md). Results of the default build are in [docs/results/quartus_default.md](docs/results/quartus_default.md).

`scripts/quartus_sweep.py` compiles a grid of (W, N_MAC, PLANT) configurations and collects the fit and timing summaries into `docs/results/quartus_sweep.csv`; run it on the machine with Quartus (see [docs/results/quartus_sweep.md](docs/results/quartus_sweep.md)). The 48-build sweep (2026-12-11) shows the linear plant meets 50 MHz in every configuration, while the nonlinear plant (`PLANT=1`) needs `MUL_LAT=2`: it fails by 10 to 13 ns at `MUL_LAT=0`. `--dry-run` only prepares the directories and prints the commands.

## Physical parameters

The quadrotor parameters come from the source cited in `SOURCE` in `model/params.py`, with per-value provenance notes there. No physical constant is used without a cited source.

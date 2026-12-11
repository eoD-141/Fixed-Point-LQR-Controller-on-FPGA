# Fixed-Point LQR Controller on FPGA

[![CI](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml/badge.svg)](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml)

A fixed-point LQR controller for a planar quadrotor, written in Verilog-2001 for the Terasic DE10-Lite (MAX 10, `10M50DAF484C7G`, 50 MHz). The controller and a discrete-time plant model run together on the chip, closing the loop on-chip. A Python model is a bit-exact twin of the RTL, so the hardware can be checked against it sample by sample. This is a portfolio project.

## Status

Plan 1 (core and closed loop): the parameterised LQR core, the on-chip linear plant, the closed-loop system, a UART register bridge and a DE10-Lite top level, with Python model, pytest tests and cocotb RTL tests.

Plan 4 (nonlinear plant and word-length study), on branch `feature/nonlinear-plant-fxp-study`: a nonlinear plant with a CORDIC sin/cos, selectable at build time; independent plant and controller rounding; a pipelined adder tree in the core; parallel-safe cocotb tests; the code for the fixed-point word-length study; and a Quartus configuration sweep script. The word-length study has not been run yet, and the Quartus project has not been compiled yet, so there are no study, synthesis or timing results. The HMI comes from a separate plan.

## Layout

| Path | Contents |
| --- | --- |
| `model/` | Python model: physical parameters (`params.py`), fixed-point formats, bit-exact twin (`twin.py`), float nonlinear plant (`nonlinear.py`), nonlinear integer twin with CORDIC (`twin_nl.py`), word-length study (`study.py`), parameter generator (`gen_params.py`) |
| `scripts/` | `check_generated.py`, `fxp_study.py` (word-length study driver), `quartus_sweep.py` (Quartus configuration sweep) |
| `rtl/` | Verilog-2001 sources; `rtl/gen/lqr_params.vh` is generated (W=18) |
| `tests/` | pytest tests of the model and project files |
| `sim/` | cocotb RTL tests with pytest runners; `sim/vectors/` holds generated vectors |
| `quartus/` | Quartus project for the DE10-Lite (see `quartus/README.md`) |
| `docs/` | Register map, results (`docs/results/`), design spec and plans |
| `matlab/` | MATLAB reference scripts |

Documents: [design spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md), [implementation plan](docs/superpowers/plans/2026-12-11-lqr-core-and-closed-loop.md), [register map](docs/register_map.md).

## Setup (WSL, Ubuntu)

    sudo apt install iverilog python3-venv
    python3 -m venv .venv
    . .venv/bin/activate
    pip install -r requirements.txt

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

Options: `--W`, `--modes`, `--plants` restrict the grid; `--rtl` also runs the RTL bit-exactness sweep (pytest, `sim/test_study_rtl.py`). Output goes to `docs/results/fxp_study/` (`results.csv`, `baseline.csv`, plots) and `docs/results/fxp_study.md`. The findings text in that file lives between the `FINDINGS` markers and is written by hand; re-runs preserve it. The study has not been run yet, so no results are reported here.

## Build in Quartus

See [quartus/README.md](quartus/README.md). The compile has not been run yet; once it has, the results go in [docs/results/quartus_default.md](docs/results/quartus_default.md).

`scripts/quartus_sweep.py` compiles a grid of (W, N_MAC, PLANT) configurations and collects the fit and timing summaries into `docs/results/quartus_sweep.csv`; run it on the machine with Quartus (see [docs/results/quartus_sweep.md](docs/results/quartus_sweep.md)). `--dry-run` only prepares the directories and prints the commands.

## Physical parameters

The quadrotor parameters come from the source cited in `SOURCE` in `model/params.py`, with per-value provenance notes there. No physical constant is used without a cited source.

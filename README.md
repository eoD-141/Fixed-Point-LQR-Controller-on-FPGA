# Fixed-Point LQR Controller on FPGA

[![CI](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml/badge.svg)](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/actions/workflows/ci.yml)

A fixed-point LQR controller for a planar quadrotor, written in Verilog-2001 for the Terasic DE10-Lite (MAX 10, `10M50DAF484C7G`, 50 MHz). The controller and a discrete-time plant model run together on the chip, closing the loop on-chip. A Python model is a bit-exact twin of the RTL, so the hardware can be checked against it sample by sample. This is a portfolio project.

## Status

Plan 1 of 4 (core and closed loop): the parameterised LQR core, the on-chip linear plant, the closed-loop system, a UART register bridge and a DE10-Lite top level, with Python model, pytest tests and cocotb RTL tests. The default build compiles in Quartus Prime 25.1std Lite for the DE10-Lite and meets the 50 MHz clock (setup slack +1.074 ns, Fmax 52.84 MHz, 5,391 logic elements, 12 of 288 9-bit multipliers); see [docs/results/quartus_default.md](docs/results/quartus_default.md). Plan 2 of 4 (HMI live mode): a desktop HMI (`python -m hmi`) flies the drone on the bit-exact twin with click-to-set targets, kicks, Q/R retuning (formats follow the gains), word-length and rounding selectors and CSV export; see [docs/hmi.md](docs/hmi.md). Plan 3 of 4 (HMI RTL mode): *Run in RTL* replays the recent flight through the Verilog with cocotb, overlays the RTL traces and checks them tick by tick against the twin. The nonlinear plant and the fixed-point word-length study come in Plan 4.

## Layout

| Path | Contents |
| --- | --- |
| `model/` | Python model: physical parameters (`params.py`), fixed-point formats, bit-exact twin, parameter generator (`gen_params.py`) |
| `rtl/` | Verilog-2001 sources; `rtl/gen/lqr_params.vh` is generated (W=18) |
| `tests/` | pytest tests of the model and project files |
| `sim/` | cocotb RTL tests with pytest runners; `sim/vectors/` holds generated vectors |
| `quartus/` | Quartus project for the DE10-Lite (see `quartus/README.md`) |
| `docs/` | Register map, results template, design spec, implementation plans, HMI guide (`hmi.md`) |
| `matlab/` | MATLAB reference scripts |
| `hmi/` | Desktop HMI (PySide6 + pyqtgraph): engine on the twin, drone view, plots, controls |

Documents: [design spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md), implementation plans [1](docs/superpowers/plans/2026-12-11-lqr-core-and-closed-loop.md), [2](docs/superpowers/plans/2026-12-11-hmi-live-mode.md) and [3](docs/superpowers/plans/2026-12-11-hmi-rtl-mode.md), [HMI guide](docs/hmi.md), [register map](docs/register_map.md).

## Setup (WSL, Ubuntu)

    sudo apt install iverilog python3-venv
    python3 -m venv .venv
    . .venv/bin/activate
    pip install -r requirements.txt
    pip install -r requirements-hmi.txt     # for the HMI only

Python, cocotb and Icarus run in WSL; Quartus runs on Windows.

## Run the tests

    python -m pytest tests sim -v

The simulator is chosen by the `SIM` environment variable (default `icarus`). CI runs the same command on GitHub Actions (Ubuntu 24.04, Python 3.11), after checking that the committed generated files are current.

## Regenerate parameters

    python -m model.gen_params --W 18

writes `rtl/gen/lqr_params.vh` and `sim/vectors/default.json`. Options: `--WP` (plant word length, default 32), `--mode nearest|trunc`, `--out-vh`, `--out-json`. W is supported from 8 to 24. For another word length, write to a scratch path so the committed W=18 files stay unchanged:

    python -m model.gen_params --W 14 --out-vh /tmp/lqr_params.vh --out-json /tmp/default.json

The committed files must be the W=18 output; CI checks this with `python scripts/check_generated.py` (exact match for the header and all integer constants, a 1e-9 relative tolerance for the reference float matrices, which differ in the last digits between numpy/scipy versions).

## Build in Quartus

See [quartus/README.md](quartus/README.md). Results of the default build are in [docs/results/quartus_default.md](docs/results/quartus_default.md).

## Physical parameters

The quadrotor parameters come from the source cited in `SOURCE` in `model/params.py`, with per-value provenance notes there. No physical constant is used without a cited source.

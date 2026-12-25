# Quartus project (DE10-Lite, 10M50DAF484C7G)

Files: `lqr_fpga.qpf` (project), `lqr_fpga.qsf` (device, sources, pins), `lqr_fpga.sdc` (timing), `build.tcl` (batch compile).
Pin sources are cited at the top of the `.qsf`. Compiled with Quartus Prime 25.1std Lite on 2026-12-11: timing met at 50 MHz with the defaults (setup slack +1.074 ns, Fmax 52.84 MHz, slow 85C), zero unconstrained paths. Numbers in `docs/results/quartus_default.md`.

## Two projects
`lqr_fpga` (top `de10lite_top`) is the design behind the published timing and area numbers. `lqr_demo` (top `rtl/demo/de10lite_demo_top.v`) is the stand-alone board demo around the same core, with VGA; build it with `quartus_sh -t build_demo.tcl` and follow [`docs/bring_up.md`](../docs/bring_up.md). The rest of this page is about `lqr_fpga`.

## Run on Windows
Open a Quartus Prime command shell (Quartus Prime Lite with MAX 10 device support) and run:

    cd <repo>\quartus
    quartus_sh -t build.tcl

`build.tcl` changes to its own directory, so it also works when started from elsewhere. Alternatively open `lqr_fpga.qpf` in the GUI and press Compile. Reports land in `quartus\output_files\`.

## What to check
1. Timing Analyzer, **Slow 1200mV 85C Model**, setup summary for `clk50`: worst slack >= 0.
2. Report Unconstrained Paths: expect zero unconstrained setup/hold paths and clocks, because all non-clock I/O is cut with false paths in the `.sdc`. The 2026-12-11 build reports 0; if any appear after a change, add constraints for them.
3. Fitter, Resource Usage: "Embedded Multiplier 9-bit elements" > 0 (otherwise the datapath was optimised away).
4. Copy the numbers into `docs/results/quartus_default.md`.

## Fallback if setup slack < 0
`de10lite_top` exposes `N_MAC` (default 2) and `MUL_LAT` (default 0), passed to `lqr_system`. In `lqr_fpga.qsf` uncomment

    set_parameter -name MUL_LAT 2

and rebuild. With `MUL_LAT=2` every `fxp_mul` registers its inputs and its product (`rtl/fxp_mul.v`), so the multiply sits between two registers; the MAX 10 embedded multiplier has its own input and output registers that such registers can be placed in (MAX 10 Embedded Multipliers User Guide: [Input Register](https://www.intel.com/content/www/us/en/docs/programmable/683467/current/input-register.html), [Output Register](https://www.intel.com/content/www/us/en/docs/programmable/683467/current/output-register.html)). Whether the Fitter actually used them shows in its resource/DSP report. `MUL_LAT=1` only adds an output register, leaving the multiplier's input path unregistered.

Record in the results doc that the fallback was needed. Results stay bit-exact for any `MUL_LAT`; one tick takes more cycles: 2·MUL_LAT more for PLANT=0 (MUL_LAT in the controller plus MUL_LAT in plant_linear) and MUL_LAT more for PLANT=1 (only in the controller: `plant_nonlinear` has its own fixed 4-stage multiply pipeline and ignores MUL_LAT; its tick length is data dependent, see `docs/register_map.md`). TICK_LATENCY formula in `rtl/lqr_system.v` and `docs/register_map.md`.

## Consistency check (no Quartus needed)
`python3 -m pytest tests/test_quartus_project.py` checks pin and I/O-standard coverage against the top-level ports, that listed files exist, and that `iverilog -g2005 -s de10lite_top` elaborates the file list. `tests/test_quartus_demo.py` does the same kind of checks for `lqr_demo`.

## Configuration sweep
`python scripts/quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 --mul-lat 0 2` compiles a copy of this project for each configuration (own parameter header and `set_parameter` overrides) in `build/quartus_sweep/` and appends the fit/timing numbers to `docs/results/quartus_sweep.csv`. `--dry-run` prints the commands only. See `docs/results/quartus_sweep.md`. Measured result (2026-12-11, before the plant pipeline): the nonlinear plant (`PLANT 1`) missed 50 MHz by 10 to 13 ns at `MUL_LAT 0` and met it at `MUL_LAT 2`. `plant_nonlinear` now has its own fixed 4-stage multiply pipeline (issue, multiply, round-shift, post-op + saturate), so it no longer depends on `MUL_LAT`. Recompiled on 2026-12-21 with the command below: all 24 nonlinear builds meet 50 MHz, `MUL_LAT 0` included (+0.831 to +4.554 ns; `docs/results/quartus_sweep.md`):

    python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 1 --mul-lat 0 2 --csv docs\results\quartus_sweep_pipelined.csv

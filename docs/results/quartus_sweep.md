# Quartus configuration sweep (DE10-Lite, 10M50DAF484C7G)

Status: **not yet run.** Quartus was not available when the script was written; the parsers are tested only against hand-written fixtures in the documented `.summary` layout (`tests/test_quartus_sweep.py`), not against real Quartus output. If a real report differs, fix the parser and its fixture first.

## How to run (Windows, Quartus Prime Lite with MAX 10 support)
From the repo root, in a shell where `quartus_sh` is on PATH (a Quartus command shell), or with `--quartus-bin`:

    python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1
    python scripts\quartus_sweep.py --dry-run --W 18 --nmac 2 --plant 0
    python scripts\quartus_sweep.py --quartus-bin C:\intelFPGA_lite\<ver>\quartus\bin64 --W 18

The default grid is 6 x 2 x 2 = 24 full compiles (`--mul-lat` defaults to 0 and also accepts several values); expect a long run. `--dry-run` creates the per-configuration directories and prints the commands without running Quartus or touching the CSV.

Each configuration is built in `build/quartus_sweep/W<W>_N<N_MAC>_M<MUL_LAT>_P<PLANT>/` (git-ignored): a copy of `quartus/` with its own `gen/lqr_params.vh` (from `model.gen_params`, the qsf `SEARCH_PATH` points there), absolute paths to the repo's `rtl/` files, and `set_parameter` lines for `N_MAC`, `MUL_LAT`, `PLANT`. `quartus.log` in that directory holds the Quartus output. One row per configuration is appended to `docs/results/quartus_sweep.csv` (columns: tag, W, N_MAC, MUL_LAT, PLANT, status, logic_elements, registers, mult9, memory_bits, worst_setup_slack, setup_slack_by_clock_corner). A value missing from a report is left empty, never guessed. A configuration whose Quartus cannot be started (or whose directory cannot be prepared) still gets a row, with `status` `launch_failed(...)` / `prepare_failed(...)` and empty numbers; the sweep goes on with the next configuration. Re-runs append rows to the CSV (nothing is overwritten or de-duplicated), so a repeated configuration appears twice: delete the old rows or the file before a clean re-run. Copy the CSV rows into the table below.

For `--plant 1` use `--mul-lat 0 2`, e.g. `python scripts\quartus_sweep.py --W 18 --nmac 2 --plant 1 --mul-lat 0 2`. At `MUL_LAT=0` the nonlinear plant's multiply-round-add-saturate steps (`rtl/plant_nonlinear.v`) are single-cycle combinational paths, a likely timing risk (unmeasured), so the sweep may give no passing `PLANT=1` point unless `MUL_LAT=2` is included.

## What to look at
- `PLANT=1` (nonlinear plant): the likely critical paths are the plant_nonlinear 2WP+3-bit pre-saturation path and the CORDIC barrel shifter. Check these in the Timing Analyzer path report when setup slack is negative at `PLANT=1`; if so, `--mul-lat 2` is the first fallback (see `quartus/README.md`).
- `N_MAC=12` exercises the new adder tree (Task 3); compare its slack and logic-element count with `N_MAC=2`.
- Slack is in ns; the worst value over all corners/clocks is in `worst_setup_slack`, every value in `setup_slack_by_clock_corner`. The README criterion is the Slow 1200mV 85C model setup slack for the 50 MHz clock >= 0.

## Results
| W | N_MAC | MUL_LAT | PLANT | LEs | registers | 9-bit mult | memory bits | worst setup slack (ns) |
|---|---|---|---|---|---|---|---|---|
| not yet run | | | | | | | | |

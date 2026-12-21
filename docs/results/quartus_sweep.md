# Quartus configuration sweep (DE10-Lite, 10M50DAF484C7G)

Status: **run on 2026-12-11** on the project owner's Windows PC, Quartus Prime 25.1std.0 Lite (Build 1129), 48 full compiles: `python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 --mul-lat 0 2`. Branch `feature/nonlinear-plant-fxp-study`, RTL as of `8d64ac6` (the run started at `58e66c0`; the later merge of `main` changed only `model/formats.py`, and the regenerated `lqr_params.vh` is byte-identical for every W). All 48 builds finished with status `ok`.

Parser check against real Quartus output: `W18_N2_M0_P0` (the repo defaults) reproduces the stand-alone default build in `quartus_default.md` exactly (5,391 LEs, 2,399 registers, 12 mult9, +1.074 ns), and the CSV rows for `W8_N2_M0_P1` and `W24_N12_M2_P1` were compared field by field with their `lqr_fpga.fit.summary` / `lqr_fpga.sta.summary` files. Real Quartus 25.1 summaries use the layout the fixtures assume, so no parser change was needed.

> **Note (2026-12-21):** the `PLANT=1` rows below were compiled before `plant_nonlinear` got its own fixed 4-stage multiply pipeline (branch `feature/pipelined-nonlinear-plant`). They describe the old plant, whose timing depended on `MUL_LAT`. The pipelined plant no longer uses `MUL_LAT`; its Quartus results go in a separate CSV (`quartus_sweep_pipelined.csv`, see `quartus/README.md`) and a section below once compiled.

## How to run (Windows, Quartus Prime Lite with MAX 10 support)
From the repo root, in a shell where `quartus_sh` is on PATH (a Quartus command shell), or with `--quartus-bin`:

    python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1
    python scripts\quartus_sweep.py --dry-run --W 18 --nmac 2 --plant 0
    python scripts\quartus_sweep.py --quartus-bin C:\intelFPGA_lite\<ver>\quartus\bin64 --W 18

The default grid is 6 x 2 x 2 = 24 full compiles (`--mul-lat` defaults to 0 and also accepts several values); expect a long run. `--dry-run` creates the per-configuration directories and prints the commands without running Quartus or touching the CSV.

Each configuration is built in `build/quartus_sweep/W<W>_N<N_MAC>_M<MUL_LAT>_P<PLANT>/` (git-ignored): a copy of `quartus/` with its own `gen/lqr_params.vh` (from `model.gen_params`, the qsf `SEARCH_PATH` points there), absolute paths to the repo's `rtl/` files, and `set_parameter` lines for `N_MAC`, `MUL_LAT`, `PLANT`. `quartus.log` in that directory holds the Quartus output. One row per configuration is appended to `docs/results/quartus_sweep.csv` (columns: tag, W, N_MAC, MUL_LAT, PLANT, status, logic_elements, registers, mult9, memory_bits, worst_setup_slack, setup_slack_by_clock_corner). A value missing from a report is left empty, never guessed. A configuration whose Quartus cannot be started (or whose directory cannot be prepared) still gets a row, with `status` `launch_failed(...)` / `prepare_failed(...)` and empty numbers; the sweep goes on with the next configuration. Re-runs append rows to the CSV (nothing is overwritten or de-duplicated), so a repeated configuration appears twice: delete the old rows or the file before a clean re-run. Copy the CSV rows into the table below.

For `--plant 1` use `--mul-lat 0 2`, e.g. `python scripts\quartus_sweep.py --W 18 --nmac 2 --plant 1 --mul-lat 0 2`. At `MUL_LAT=0` the nonlinear plant's multiply-round-add-saturate steps (`rtl/plant_nonlinear.v`) are single-cycle combinational paths, a timing risk; the measurements below confirm it: no `PLANT=1` point passes at `MUL_LAT=0`, and every one passes at `MUL_LAT=2`.

## What to look at
- `PLANT=1` (nonlinear plant): before the sweep, the expected critical paths were the plant_nonlinear 2WP+3-bit pre-saturation path and the CORDIC barrel shifter. The sweep measured the first (see Findings: `dvz_r` -> `xn0_r`); the CORDIC is not on the worst path. Build `PLANT=1` with `--mul-lat 2`.
- `N_MAC=12` exercises the new adder tree (Task 3); compare its slack and logic-element count with `N_MAC=2`.
- Slack is in ns; the worst value over all corners/clocks is in `worst_setup_slack`, every value in `setup_slack_by_clock_corner`. The README criterion is the Slow 1200mV 85C model setup slack for the 50 MHz clock >= 0.

## Findings
- **Linear plant (`PLANT=0`) meets 50 MHz in all 24 configurations**, at `MUL_LAT=0` too. The tightest is W=24, N_MAC=12, MUL_LAT=0 at +0.631 ns; `MUL_LAT=2` gives +3.2 to +7.2 ns.
- **Nonlinear plant (`PLANT=1`) fails 50 MHz at `MUL_LAT=0` in all 12 configurations**: setup slack -10.36 to -13.14 ns, Fmax 30.2 to 32.9 MHz (slow 85C). **With `MUL_LAT=2` all 12 pass**, +2.95 to +5.23 ns.
- **Where it fails:** for W=18, N_MAC=2, PLANT=1, MUL_LAT=0 the three worst paths run inside `plant_nonlinear`, from `dvz_r[2]` to `xn0_r[28]`, slack -11.74 ns with a 31.6 ns data delay. That is the plant's state-update multiply-round-add-saturate chain. The CORDIC is not on the worst path.
- **Hold** is met everywhere: worst +0.140 ns (fast 0C model). No configuration uses memory bits.
- **N_MAC=12** (adder tree) costs 584 to 1,662 more LEs and 10 to 70 more 9-bit multiplier elements than N_MAC=2, with similar slack. The multiplier count steps up at W=20 and W=24 (22 at N_MAC=2, 92 at N_MAC=12).
- **Recommendation (for the old plant):** build the nonlinear plant only with `MUL_LAT=2`. The defaults (`PLANT=0`, `MUL_LAT=0`) stay as they are. Superseded by the pipelined plant once its compile confirms timing (note at the top).

## Results
Worst setup slack is the minimum over the three corner models (it is always the slow 85C model here). Fmax and hold slack were read from each build's `lqr_fpga.sta.rpt` / `.sta.summary`; they are not in the CSV.

| W | N_MAC | MUL_LAT | PLANT | LEs | registers | 9-bit mult | memory bits | worst setup slack (ns) | Fmax slow 85C (MHz) | worst hold slack (ns) | 50 MHz |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 8 | 2 | 0 | 0 | 3,039 | 1,579 | 10 | 0 | +1.031 | 52.72 | +0.142 | met |
| 8 | 2 | 0 | 1 | 4,426 | 1,752 | 10 | 0 | -12.821 | 30.47 | +0.148 | **fails** |
| 8 | 2 | 2 | 0 | 3,104 | 1,670 | 10 | 0 | +7.039 | 77.15 | +0.147 | met |
| 8 | 2 | 2 | 1 | 4,455 | 1,836 | 10 | 0 | +2.954 | 58.66 | +0.148 | met |
| 8 | 12 | 0 | 0 | 3,704 | 1,828 | 20 | 0 | +1.296 | 53.46 | +0.148 | met |
| 8 | 12 | 0 | 1 | 5,103 | 2,001 | 20 | 0 | -13.138 | 30.18 | +0.147 | **fails** |
| 8 | 12 | 2 | 0 | 3,789 | 2,017 | 20 | 0 | +7.189 | 78.06 | +0.148 | met |
| 8 | 12 | 2 | 1 | 5,142 | 2,183 | 20 | 0 | +3.442 | 60.39 | +0.148 | met |
| 12 | 2 | 0 | 0 | 4,182 | 1,907 | 12 | 0 | +0.907 | 52.38 | +0.148 | met |
| 12 | 2 | 0 | 1 | 5,602 | 2,080 | 12 | 0 | -11.349 | 31.9 | +0.142 | **fails** |
| 12 | 2 | 2 | 0 | 4,238 | 2,022 | 12 | 0 | +5.809 | 70.47 | +0.148 | met |
| 12 | 2 | 2 | 1 | 5,584 | 2,184 | 12 | 0 | +4.320 | 63.78 | +0.148 | met |
| 12 | 12 | 0 | 0 | 4,766 | 2,244 | 32 | 0 | +0.983 | 52.58 | +0.148 | met |
| 12 | 12 | 0 | 1 | 6,208 | 2,417 | 32 | 0 | -10.644 | 32.63 | +0.149 | **fails** |
| 12 | 12 | 2 | 0 | 4,868 | 2,497 | 32 | 0 | +5.067 | 66.97 | +0.147 | met |
| 12 | 12 | 2 | 1 | 6,241 | 2,659 | 32 | 0 | +4.213 | 63.34 | +0.148 | met |
| 16 | 2 | 0 | 0 | 4,049 | 2,235 | 12 | 0 | +0.657 | 51.7 | +0.148 | met |
| 16 | 2 | 0 | 1 | 5,382 | 2,408 | 12 | 0 | -12.207 | 31.05 | +0.147 | **fails** |
| 16 | 2 | 2 | 0 | 4,111 | 2,350 | 12 | 0 | +6.862 | 76.12 | +0.148 | met |
| 16 | 2 | 2 | 1 | 5,444 | 2,508 | 12 | 0 | +4.197 | 63.28 | +0.148 | met |
| 16 | 12 | 0 | 0 | 5,151 | 2,660 | 32 | 0 | +0.884 | 52.31 | +0.148 | met |
| 16 | 12 | 0 | 1 | 6,500 | 2,833 | 32 | 0 | -11.636 | 31.61 | +0.141 | **fails** |
| 16 | 12 | 2 | 0 | 5,298 | 2,977 | 32 | 0 | +5.728 | 70.07 | +0.148 | met |
| 16 | 12 | 2 | 1 | 6,618 | 3,135 | 32 | 0 | +3.792 | 61.7 | +0.147 | met |
| 18 | 2 | 0 | 0 | 5,391 | 2,399 | 12 | 0 | +1.074 | 52.84 | +0.147 | met |
| 18 | 2 | 0 | 1 | 6,768 | 2,572 | 12 | 0 | -11.740 | 31.51 | +0.148 | **fails** |
| 18 | 2 | 2 | 0 | 5,423 | 2,570 | 12 | 0 | +4.317 | 63.76 | +0.148 | met |
| 18 | 2 | 2 | 1 | 6,769 | 2,728 | 12 | 0 | +4.488 | 64.47 | +0.148 | met |
| 18 | 12 | 0 | 0 | 6,070 | 2,868 | 32 | 0 | +0.925 | 52.42 | +0.147 | met |
| 18 | 12 | 0 | 1 | 7,422 | 3,041 | 32 | 0 | -12.759 | 30.53 | +0.141 | **fails** |
| 18 | 12 | 2 | 0 | 6,199 | 3,217 | 32 | 0 | +3.248 | 59.69 | +0.147 | met |
| 18 | 12 | 2 | 1 | 7,510 | 3,373 | 32 | 0 | +4.339 | 63.85 | +0.147 | met |
| 20 | 2 | 0 | 0 | 5,836 | 2,563 | 22 | 0 | +0.707 | 51.83 | +0.140 | met |
| 20 | 2 | 0 | 1 | 7,116 | 2,736 | 22 | 0 | -10.917 | 32.34 | +0.140 | **fails** |
| 20 | 2 | 2 | 0 | 5,895 | 2,822 | 22 | 0 | +5.243 | 67.76 | +0.147 | met |
| 20 | 2 | 2 | 1 | 7,189 | 2,976 | 22 | 0 | +3.200 | 59.52 | +0.147 | met |
| 20 | 12 | 0 | 0 | 6,979 | 3,076 | 92 | 0 | +1.296 | 53.46 | +0.147 | met |
| 20 | 12 | 0 | 1 | 8,320 | 3,249 | 92 | 0 | -12.059 | 31.19 | +0.148 | **fails** |
| 20 | 12 | 2 | 0 | 7,341 | 3,937 | 92 | 0 | +5.063 | 66.95 | +0.148 | met |
| 20 | 12 | 2 | 1 | 8,647 | 4,091 | 92 | 0 | +4.774 | 65.68 | +0.148 | met |
| 24 | 2 | 0 | 0 | 6,758 | 2,891 | 22 | 0 | +0.834 | 52.18 | +0.148 | met |
| 24 | 2 | 0 | 1 | 8,042 | 3,064 | 22 | 0 | -11.799 | 31.45 | +0.143 | **fails** |
| 24 | 2 | 2 | 0 | 6,864 | 3,138 | 22 | 0 | +5.498 | 68.96 | +0.148 | met |
| 24 | 2 | 2 | 1 | 8,131 | 3,288 | 22 | 0 | +3.651 | 61.17 | +0.148 | met |
| 24 | 12 | 0 | 0 | 8,404 | 3,924 | 92 | 0 | +0.631 | 51.63 | +0.147 | met |
| 24 | 12 | 0 | 1 | 9,704 | 4,097 | 92 | 0 | -10.362 | 32.94 | +0.141 | **fails** |
| 24 | 12 | 2 | 0 | 8,469 | 4,513 | 92 | 0 | +5.121 | 67.21 | +0.147 | met |
| 24 | 12 | 2 | 1 | 9,745 | 4,663 | 92 | 0 | +5.232 | 67.71 | +0.147 | met |

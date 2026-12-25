# Quartus configuration sweep (DE10-Lite, 10M50DAF484C7G)

Status: **run on 2026-12-11** on the project owner's Windows PC, Quartus Prime 25.1std.0 Lite (Build 1129), 48 full compiles: `python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 --mul-lat 0 2`. Branch `feature/nonlinear-plant-fxp-study`, RTL as of `6c5ae9e` (the run started at `60e7ba7`; the later merge of `main` changed only `model/formats.py`, and the regenerated `lqr_params.vh` is byte-identical for every W). All 48 builds finished with status `ok`.

Parser check against real Quartus output: `W18_N2_M0_P0` (the repo defaults) reproduces the stand-alone default build in `quartus_default.md` exactly (5,391 LEs, 2,399 registers, 12 mult9, +1.074 ns), and the CSV rows for `W8_N2_M0_P1` and `W24_N12_M2_P1` were compared field by field with their `lqr_fpga.fit.summary` / `lqr_fpga.sta.summary` files. Real Quartus 25.1 summaries use the layout the fixtures assume, so no parser change was needed.

> **Note (2026-12-21):** the `PLANT=1` rows in the main table below were compiled before `plant_nonlinear` got its own fixed 4-stage multiply pipeline. They describe the old plant, whose timing depended on `MUL_LAT`. The pipelined plant was compiled again on 2026-12-21; see the next section.

## Pipelined nonlinear plant (2026-12-21)

Status: **run on 2026-12-21** on the project owner's Windows PC, Quartus Prime 25.1std.0 Lite (Build 1129), 24 full compiles of the nonlinear half of the grid, branch `feature/pipelined-nonlinear-plant` at `8f6bd3b`:

    python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 1 --mul-lat 0 2 --csv docs\results\quartus_sweep_pipelined.csv

CSV: [quartus_sweep_pipelined.csv](quartus_sweep_pipelined.csv). All 24 builds finished `ok`. One extra row (`W18_N2_M0_P1`, `prepare_failed`: Windows reported the build folder in use because a shell's working directory was inside it) and one duplicate of the same configuration were removed; the rerun gave the same numbers as the first build of that configuration. Fmax below is 1000 / (20 − slack) at slow 85C; this formula reproduces every Fmax of the main table and the 55.20 MHz the Timing Analyzer reported for W=18, N_MAC=2, MUL_LAT=0.

**Findings**
- **All 24 pipelined nonlinear builds meet 50 MHz, at `MUL_LAT=0` too** (slow 85C worst setup slack +0.831 to +4.554 ns at `MUL_LAT=0`, +3.030 to +5.099 ns at `MUL_LAT=2`). The old plant failed every `MUL_LAT=0` build by 10.4 to 13.1 ns. The rule "build `PLANT=1` only with `MUL_LAT=2`" is retired.
- **The critical path left the plant.** For W=18, N_MAC=2, MUL_LAT=0 the three worst paths run inside `lqr_core`, from `cnt[2]` to `g_mac[1].a1[38..36]` (+1.884, +1.967, +2.002 ns; data delays 18.0 ns). The worst path inside `plant_nonlinear` (`x_r[35]` → `xn0_r[0]`) has +4.814 ns (15.1 ns data delay). This is the same controller MAC path that limits the linear builds at `MUL_LAT=0` (+0.631 to +1.296 ns), which is why the N_MAC=2, MUL_LAT=0 points at W=18, 20, 24 are the tightest (+1.884, +1.177, +0.831 ns).
- **Area:** the pipeline costs little. W=18, N_MAC=2, MUL_LAT=0: 6,856 LEs, 2,683 registers, 12 nine-bit multipliers, versus 6,769 LEs and +4.488 ns for the old plant's recommended `MUL_LAT=2` build. No configuration uses memory bits.

| W | N_MAC | MUL_LAT | LEs | registers | 9-bit mult | slack, old plant (ns) | slack, pipelined plant (ns) | Fmax (MHz) | 50 MHz |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 8 | 2 | 0 | 4,568 | 1,883 | 10 | -12.821 | +3.348 | 60.05 | met |
| 8 | 2 | 2 | 4,616 | 1,910 | 10 | +2.954 | +3.791 | 61.69 | met |
| 8 | 12 | 0 | 5,243 | 2,132 | 20 | -13.138 | +4.119 | 62.97 | met |
| 8 | 12 | 2 | 5,304 | 2,257 | 20 | +3.442 | +4.471 | 64.40 | met |
| 12 | 2 | 0 | 5,683 | 2,203 | 12 | -11.349 | +4.047 | 62.68 | met |
| 12 | 2 | 2 | 5,735 | 2,254 | 12 | +4.320 | +3.348 | 60.05 | met |
| 12 | 12 | 0 | 6,272 | 2,540 | 32 | -10.644 | +4.554 | 64.74 | met |
| 12 | 12 | 2 | 6,369 | 2,729 | 32 | +4.213 | +3.030 | 58.93 | met |
| 16 | 2 | 0 | 5,513 | 2,523 | 12 | -12.207 | +4.248 | 63.48 | met |
| 16 | 2 | 2 | 5,581 | 2,574 | 12 | +4.197 | +4.702 | 65.37 | met |
| 16 | 12 | 0 | 6,607 | 2,948 | 32 | -11.636 | +2.992 | 58.80 | met |
| 16 | 12 | 2 | 6,727 | 3,201 | 32 | +3.792 | +3.556 | 60.81 | met |
| 18 | 2 | 0 | 6,856 | 2,683 | 12 | -11.740 | +1.884 | 55.20 | met |
| 18 | 2 | 2 | 6,845 | 2,792 | 12 | +4.488 | +4.613 | 64.99 | met |
| 18 | 12 | 0 | 7,469 | 3,152 | 32 | -12.759 | +4.472 | 64.40 | met |
| 18 | 12 | 2 | 7,613 | 3,437 | 32 | +4.339 | +4.339 | 63.85 | met |
| 20 | 2 | 0 | 7,231 | 2,843 | 22 | -10.917 | +1.177 | 53.13 | met |
| 20 | 2 | 2 | 7,301 | 3,038 | 22 | +3.200 | +4.131 | 63.02 | met |
| 20 | 12 | 0 | 8,378 | 3,356 | 92 | -12.059 | +4.440 | 64.27 | met |
| 20 | 12 | 2 | 8,742 | 4,153 | 92 | +4.774 | +4.602 | 64.94 | met |
| 24 | 2 | 0 | 8,077 | 3,163 | 22 | -11.799 | +0.831 | 52.17 | met |
| 24 | 2 | 2 | 8,175 | 3,346 | 22 | +3.651 | +4.841 | 65.97 | met |
| 24 | 12 | 0 | 9,676 | 4,196 | 92 | -10.362 | +3.811 | 61.77 | met |
| 24 | 12 | 2 | 9,809 | 4,721 | 92 | +5.232 | +5.099 | 67.11 | met |

## How to run (Windows, Quartus Prime Lite with MAX 10 support)
From the repo root, in a shell where `quartus_sh` is on PATH (a Quartus command shell), or with `--quartus-bin`:

    python scripts\quartus_sweep.py --W 8 12 16 18 20 24 --nmac 2 12 --plant 0 1 --mul-lat 0 2
    python scripts\quartus_sweep.py --dry-run --W 18 --nmac 2 --plant 0
    python scripts\quartus_sweep.py --quartus-bin C:\intelFPGA_lite\<ver>\quartus\bin64 --W 18

The first command is the full grid of 6 x 2 x 2 x 2 = 48 compiles; expect a long run. Without `--mul-lat` only `MUL_LAT=0` is built (24 compiles). `--dry-run` creates the per-configuration directories and prints the commands without running Quartus or touching the CSV.

Each configuration is built in `build/quartus_sweep/W<W>_N<N_MAC>_M<MUL_LAT>_P<PLANT>/` (git-ignored): a copy of `quartus/` with its own `gen/lqr_params.vh` (from `model.gen_params`, the qsf `SEARCH_PATH` points there), absolute paths to the repo's `rtl/` files, and `set_parameter` lines for `N_MAC`, `MUL_LAT`, `PLANT`. `quartus.log` in that directory holds the Quartus output. One row per configuration is appended to `docs/results/quartus_sweep.csv` (columns: tag, W, N_MAC, MUL_LAT, PLANT, status, logic_elements, registers, mult9, memory_bits, worst_setup_slack, setup_slack_by_clock_corner). A value missing from a report is left empty, never guessed. A configuration whose Quartus cannot be started (or whose directory cannot be prepared) still gets a row, with `status` `launch_failed(...)` / `prepare_failed(...)` and empty numbers; the sweep goes on with the next configuration. Re-runs append rows to the CSV (nothing is overwritten or de-duplicated), so a repeated configuration appears twice: delete the old rows or the file before a clean re-run. Copy the CSV rows into the table below.

`--plant 1` needs no special `--mul-lat` any more: the current `rtl/plant_nonlinear.v` meets 50 MHz at `MUL_LAT=0` and `MUL_LAT=2` (section above). The older `PLANT=1` rows in the table below fail at `MUL_LAT=0` because that plant did its multiply-round-add-saturate steps in one cycle.

## What to look at
- `PLANT=1` (nonlinear plant): before the sweep, the expected critical paths were the plant_nonlinear 2WP+3-bit pre-saturation path and the CORDIC barrel shifter. The sweep measured the first (see Findings: `dvz_r` -> `xn0_r`); the CORDIC is not on the worst path. Since the plant was pipelined, the worst path of the W=18, N_MAC=2, MUL_LAT=0 build is in the controller's MAC instead.
- `N_MAC=12` exercises the registered adder tree in `rtl/lqr_core.v`; compare its slack and logic-element count with `N_MAC=2`.
- Slack is in ns; the worst value over all corners/clocks is in `worst_setup_slack`, every value in `setup_slack_by_clock_corner`. The README criterion is the Slow 1200mV 85C model setup slack for the 50 MHz clock >= 0.

## Findings (48-build sweep of 2026-12-11)
- **Linear plant (`PLANT=0`) meets 50 MHz in all 24 configurations**, at `MUL_LAT=0` too. The tightest is W=24, N_MAC=12, MUL_LAT=0 at +0.631 ns; `MUL_LAT=2` gives +3.2 to +7.2 ns.
- **Nonlinear plant (`PLANT=1`) fails 50 MHz at `MUL_LAT=0` in all 12 configurations**: setup slack -10.36 to -13.14 ns, Fmax 30.2 to 32.9 MHz (slow 85C). **With `MUL_LAT=2` all 12 pass**, +2.95 to +5.23 ns.
- **Where it fails:** for W=18, N_MAC=2, PLANT=1, MUL_LAT=0 the three worst paths run inside `plant_nonlinear`, from `dvz_r[2]` to `xn0_r[28]`, slack -11.74 ns with a 31.6 ns data delay. That is the plant's state-update multiply-round-add-saturate chain. The CORDIC is not on the worst path.
- **Hold** is met everywhere: worst +0.140 ns (fast 0C model). No configuration uses memory bits.
- **N_MAC=12** (adder tree) costs 584 to 1,662 more LEs and 10 to 70 more 9-bit multiplier elements than N_MAC=2, with similar slack. The multiplier count steps up at W=20 and W=24 (22 at N_MAC=2, 92 at N_MAC=12).
- **Recommendation (for the old plant):** build the nonlinear plant only with `MUL_LAT=2`. The defaults (`PLANT=0`, `MUL_LAT=0`) stay as they are. Superseded on 2026-12-21: the pipelined plant meets 50 MHz at every `MUL_LAT` (section at the top).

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

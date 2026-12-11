# Quartus default build results (DE10-Lite, 10M50DAF484C7G)

Status: **not yet run.** Quartus was not available when the project was created. Fill in this file from the reports after running the build.

## How to run
On the Windows machine, in a Quartus Prime command shell: `cd <repo>\quartus` then `quartus_sh -t build.tcl`. Reports are in `quartus\output_files\`. See `quartus/README.md`.

## Where to copy each value from
| Item | Report file / section |
|---|---|
| Quartus version | first lines of `lqr_fpga.flow.rpt` |
| Worst setup / hold slack, Fmax | `lqr_fpga.sta.rpt`, Timing Analyzer, Slow 1200mV 85C Model (also check the Fast model for hold) |
| Unconstrained paths | `lqr_fpga.sta.rpt`, Unconstrained Paths summary |
| Logic elements, registers, memory bits, embedded multiplier 9-bit elements | `lqr_fpga.fit.summary` |

## Results (defaults: N_MAC=2, MUL_LAT=0)
| Item | Value |
|---|---|
| Quartus version | not yet run |
| Worst setup slack, clk50, slow 85C | not yet run |
| Worst hold slack, clk50 | not yet run |
| Fmax (clk50, slow 85C) | not yet run |
| Unconstrained paths | not yet run |
| Total logic elements | not yet run |
| Total registers | not yet run |
| Embedded multiplier 9-bit elements | not yet run |
| Total memory bits | not yet run |

## Fallback
Needed (setup slack < 0 with defaults)? not yet run. If yes: set `MUL_LAT 2` in `lqr_fpga.qsf` (see `quartus/README.md`), rebuild, and record the table again below.

| Item (MUL_LAT=2) | Value |
|---|---|
| Worst setup slack | not yet run |
| Fmax | not yet run |
| Logic elements / registers / multipliers | not yet run |

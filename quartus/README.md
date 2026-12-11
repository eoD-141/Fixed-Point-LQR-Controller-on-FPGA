# Quartus project (DE10-Lite, 10M50DAF484C7G)

Files: `lqr_fpga.qpf` (project), `lqr_fpga.qsf` (device, sources, pins), `lqr_fpga.sdc` (timing), `build.tcl` (batch compile).
Pin sources are cited at the top of the `.qsf`. This project has not yet been compiled (Quartus was not available when it was written).

## Run on Windows
Open a Quartus Prime command shell (Lite 18.1 or newer) and run:

    cd <repo>\quartus
    quartus_sh -t build.tcl

`build.tcl` changes to its own directory, so it also works when started from elsewhere. Alternatively open `lqr_fpga.qpf` in the GUI and press Compile. Reports land in `quartus\output_files\`.

## What to check
1. Timing Analyzer, **Slow 1200mV 85C Model**, setup summary for `clk50`: worst slack >= 0.
2. Report Unconstrained Paths: expect zero unconstrained setup/hold paths and clocks, because all non-clock I/O is cut with false paths in the `.sdc` (not yet confirmed by a Quartus run; if any remain, add constraints for them).
3. Fitter, Resource Usage: "Embedded Multiplier 9-bit elements" > 0 (otherwise the datapath was optimised away).
4. Copy the numbers into `docs/results/quartus_default.md`.

## Fallback if setup slack < 0
`de10lite_top` exposes `N_MAC` (default 2) and `MUL_LAT` (default 0), passed to `lqr_system`. In `lqr_fpga.qsf` uncomment

    set_parameter -name MUL_LAT 1

and rebuild. Record in the results doc that the fallback was needed. Note one tick then takes a few more cycles (see lqr_system.v latency comments).

## Consistency check (no Quartus needed)
`python3 -m pytest tests/test_quartus_project.py` checks pin and I/O-standard coverage against the top-level ports, that listed files exist, and that `iverilog -g2005 -s de10lite_top` elaborates the file list.

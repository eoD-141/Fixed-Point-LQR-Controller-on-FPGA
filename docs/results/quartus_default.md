# Quartus default build results (DE10-Lite, 10M50DAF484C7G)

Status: **run on 2026-12-11** on the project owner's Windows PC with Quartus Prime 25.1std.0 Lite (Build 1129 10/21/2025), using `quartus_sh -t build.tcl` from `quartus/`. Branch `feature/lqr-core-closed-loop` at commit `b161fb1`. Full compile: 0 errors, 45 warnings (reviewed below). The same configuration compiled again in the [configuration sweep](quartus_sweep.md), on later RTL (`6c5ae9e`), gave the same logic elements, registers, multipliers and setup slack.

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
| Quartus version | 25.1std.0 Build 1129 10/21/2025 SC Lite Edition |
| Worst setup slack, clk50, slow 85C | **+1.074 ns** (TNS 0.000) |
| Setup slack, slow 0C / fast 0C | +2.673 ns / +11.963 ns |
| Worst hold slack, clk50 | +0.147 ns (fast 0C model); slow 85C +0.341 ns, slow 0C +0.306 ns |
| Fmax (clk50, slow 85C) | **52.84 MHz** (restricted 52.84 MHz); slow 0C 57.71 MHz |
| Unconstrained paths | 0 (illegal clocks, unconstrained clocks, input/output ports and port paths all 0 for setup and hold) |
| Total logic elements | 5,391 / 49,760 (11 %) (4,922 combinational functions) |
| Total registers | 2,399 |
| Embedded multiplier 9-bit elements | 12 / 288 (4 %) |
| Total memory bits | 0 / 1,677,312 |
| Pins | 107 / 360 |

The Timing Analyzer reports "Design is fully constrained for setup requirements" and "... for hold requirements". Minimum pulse width slack is +9.642 ns (slow 85C).

## Fallback
Needed (setup slack < 0 with defaults)? **No.** Setup slack is +1.074 ns at 50 MHz on the slow 85C corner, so `MUL_LAT` stays 0.

For reference the fallback was also compiled once (`set_parameter -name MUL_LAT 2` uncommented, then reverted; it is not committed). The synthesis report confirms `MUL_LAT = 2` reached `lqr_system`.

| Item (MUL_LAT=2) | Value |
|---|---|
| Worst setup slack | +4.317 ns (slow 85C) |
| Worst hold slack | +0.148 ns (fast 0C) |
| Fmax | 63.76 MHz (slow 85C) |
| Logic elements / registers / multipliers | 5,423 / 2,570 / 12 nine-bit elements |

MUL_LAT=2 gains about 3.2 ns of setup margin for 171 more registers and 2·MUL_LAT = 4 more cycles per tick. It is not needed at 50 MHz.

## Warnings reviewed (45 total, none affect function or timing)
Line numbers refer to the compiled commit `b161fb1`; some files have changed since.

- **10230 truncation** in `lqr_core.v` (98, 104, 105, 112), `plant_linear.v` (115, 116, 118, 125), `regfile.v` (185, 191), `uart_rx.v` (14, 15), `uart_tx.v` (14): 32-bit integer expressions assigned to narrower counters/fields; the values fit the targets.
- **13034 / 13035 / 13009**: an always-enabled tri-state buffer was inserted on `GPIO[1]` (the UART TX output on the bidirectional GPIO header).
- **13024 / 13410 stuck pins**: `LEDR[5..8]` tied to 0 and the `HEX*[7]` decimal points tied to 1 (off), as written in `de10lite_top.v`.
- **21074 / 15610**: `KEY[1]` and `SW[3..9]` are not used.
- **15714 / I/O assignment warnings**: output pins have no explicit drive-strength assignment (defaults are used).
- **169064 / 169177**: generic MAX 10 notes on bidirectional pins without output enable and on 3.3 V interfacing (AN 447).
- **18236**: `NUM_PARALLEL_PROCESSORS` not set. **292013**: LogicLock needs a subscription licence (not used).

Quartus adds `set_global_assignment -name LAST_QUARTUS_VERSION "25.1std.0 Lite Edition"` to `lqr_fpga.qsf` when it compiles; that line was not committed.

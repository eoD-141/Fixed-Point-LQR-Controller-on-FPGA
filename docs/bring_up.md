# DE10-Lite demo and bring-up guide

How to run this project on a real Terasic DE10-Lite, from opening the box to a hardware result that is compared bit for bit with the Python twin.

**Status: not yet run on a board.** There is no board in this project so far. The demo is simulated (what is covered: [How it was checked](#how-it-was-checked)) and compiled in Quartus with timing met ([Build result](#build-result)). Anything only a board can show is marked *expected*. Fill in the [record](#record) at the end when you run it.

The drone is simulated inside the FPGA together with the controller, so the demo needs no sensors, motors or drone.

![The demo's VGA picture during a flight: the drone tilts towards the red target, its path is drawn behind it, green bars show the two rotor thrusts](img/demo_vga_flight.png)

*One VGA frame, as drawn by the Verilog in simulation (`scripts/demo_screenshots.py`): 0.5 s into a flight from (−0.75, −0.5) m to (0.75, 0.5) m.*

## What you need

| Item | Needed for |
| --- | --- |
| DE10-Lite and its USB cable | everything; the cable powers the board and programs it [1, "Board features" and §5.1] |
| PC with Quartus Prime Lite and MAX 10 support | building and programming |
| Monitor with a VGA input and a VGA cable | the picture. Without one, the displays and LEDs still work |
| USB-serial adapter with **3.3 V** signals, 3 jumper wires, `pip install pyserial` | the PC self-test (step 5) only. The DE10-Lite's own USB port is a programmer (USB-Blaster), so this design cannot use it as a serial port |

**Do not connect a 5 V serial adapter.** The header pins are 3.3-V LVTTL [1, Table 3-7]. Some adapters have a voltage jumper: set it to 3.3 V first.

## Step 1: check the board as delivered

Plug the USB cable into J3. The factory design should show a character sequence on the 7-segment displays and blinking red LEDs; KEY0 lights them all, and a VGA monitor shows a colour picture [1, §5.1]. If it does not, the problem is the board, the cable or the monitor, not this project.

Then open Quartus > Tools > Programmer > Hardware Setup and select **USB-Blaster**. If it is not listed, install the USB-Blaster driver.

## Step 2: build

In a Quartus command shell:

```bat
cd <repo>\quartus
quartus_sh -t build_demo.tcl
```

This writes `lqr_demo.sof` and `lqr_demo.pof` to `quartus\output_files_demo\`. Check `lqr_demo.sta.summary`: every slack must be positive.

## Step 3: load it until power-off

```bat
quartus_pgm -c 1 -m jtag -o "p;output_files_demo\lqr_demo.sof"
```

`-c 1` is the first programming cable. In the GUI: Programmer > Auto Detect > choose **10M50DA** > Change File > `lqr_demo.sof` > tick Program/Configure > Start [1, §3.1]. The `.sof` is lost at power-off, so nothing on the board changes permanently.

Put **all switches down** before you load it. *Expected* right after:

| Where | Expected | If not |
| --- | --- | --- |
| LEDR9 | blinks once per second (0.5 s on, 0.5 s off) | off or frozen: no ticks. Is KEY0 stuck, or SW8 up? |
| LEDR8 | on: the drone is at its target | |
| LEDR0 to LEDR7 | off | see [LEDs](#controls-and-displays) |
| HEX | `0.000` | |
| Monitor | grid, red cross in the middle, white drone on it with two equal green bars | "no signal": check the cable and the monitor's input. The signal is 640x480 at 59.5 Hz |

## Step 4: fly it

Do these in order; each one tests one more part.

1. **Target.** SW3 up. The drone tilts, flies 0.75 m to the right and stops on the red cross. In simulation this move settles within 2 cm in 1.9 s, and the longest one (1.5 m) in 2.5 s; then LEDR8 lights. HEX ends near `0.750`.
2. **Climb.** SW5 up: 0.5 m higher. With SW2..SW0 = 001, HEX shows the height.
3. **Kick.** Press KEY1. The hub flashes yellow for 20 ms (one or two frames), the drone rolls by about 0.2 rad and recovers. With SW7 up the same key is a downward gust.
4. **Slow motion.** SW8 up, then KEY1: the same kick, ten times slower and easy to follow.
5. **Why the controller matters.** SW9 up: gains are zero, the border turns orange, and the drone still hovers because nothing disturbs it. Press KEY1: it rolls over and falls. Press KEY0 with SW9 down to start again.

![Controller off: orange border, the drone has rolled over and is falling](img/demo_vga_controller_off.png)

*Simulated frame: 0.5 s after a kick with the controller off.*

LEDR2 (thrust limit) lights on a roll kick: a rotor reaches its limit for a moment, and that is normal. A move from rest does not light it. With the controller on, LEDR0, LEDR1 and LEDR3 stayed off in 200 simulated random sequences of target changes and kicks.

You can flip switches and kick at any time, also in mid-flight. The red cross jumps to the new target, but the reference the controller follows moves there at 1.5 m/s per axis. With a jump, a 1.5 m move asks for a tilt near 1 rad, outside the linear model the LQR is designed on, and a new command in such a turn could tip the drone over for good. In simulation, on the bit-exact twin, 1000 random sequences of 8 target changes and kicks all end within 0.1 mm of the last target with the moving reference, and never tilt beyond 0.63 rad; with a jumping reference 2 of the same 1000 lose the drone. [`tests/test_demo_flights.py`](../tests/test_demo_flights.py) flies the first 40 and those 2.

## Step 5: compare the board with the twin

This is the real acceptance test: it steps a 300-tick flight on the board and compares states, thrusts and flags with the Python twin, integer for integer.

Wire the adapter to the 40-pin header JP1, board powered off [1, Figure 3-18]:

| Adapter | JP1 pin | Signal | FPGA pin |
| --- | --- | --- | --- |
| TX | 1 | GPIO[0], board receives | V10 |
| RX | 2 | GPIO[1], board sends | W10 |
| GND | 12 | GND | |

Do not connect the adapter's power pin. JP1 pin 11 is 5 V, right next to the ground pin, so count twice.

```bat
pip install -r requirements.txt pyserial
python scripts\board_link.py --port COM5 status
python scripts\board_link.py --port COM5 selftest
```

Use your adapter's port (Device Manager > Ports). SW8 must be down, and leave the switches and keys alone during the test. *Expected*: `PASS: 300 ticks, 300 words read, all equal to the twin.` Then press KEY0 to give control back to the switches.

A `FAIL` line names the first tick and register that differ. "No reply" means wiring or port: swap TX and RX first. `watch` prints the state continuously, and all registers in the [register map](register_map.md) are available from Python through `SerialLink`.

## Step 6: keep it (optional)

This stores the demo in the FPGA's flash, so it starts at every power-up. It replaces the factory design; Terasic's `program.bat` from the board's System CD (`\Default\demo_batch\`) restores that [1, §5.1].

```bat
quartus_pgm -c 1 -m jtag -o "bpv;output_files_demo\lqr_demo.pof"
```

`bpv` is program, verify and blank-check (`quartus_pgm --help=o`). Then unplug the board and plug it in again: the demo should start by itself.

## Controls and displays

| Control | Function |
| --- | --- |
| KEY0 | restart (reset) |
| KEY1 | kick: 0.25 N on each rotor for 20 ticks |
| SW2..SW0 | value on HEX: 0 px, 1 pz (m), 2 θ (rad), 3 vx, 4 vz (m/s), 5 ω (rad/s), 6 F1, 7 F2 (N) |
| SW3 / SW4 | target px +0.75 m / −0.75 m (none or both: 0) |
| SW5 / SW6 | target pz +0.50 m / −0.50 m (none or both: 0) |
| SW7 | kick type: down = roll, up = downward gust |
| SW8 | slow motion, 10x |
| SW9 | controller off (K = 0) |

| LED | Meaning |
| --- | --- |
| LEDR0 to LEDR3 | sticky saturation flags: error, controller output, thrust limit, plant state. Cleared by a kick or a new target |
| LEDR4 | overrun: a tick started late. Must never light |
| LEDR5 / 6 / 7 | kick in progress / slow motion / controller off |
| LEDR8 | on target: px and pz within 2 cm |
| LEDR9 | toggles every 500 ticks: 1 Hz in real time |

**Picture.** 128 pixels per metre, grid every 0.5 m, view ±2.5 m by ±1.875 m. The drone is drawn larger than scale. Green bars are the rotor thrusts, blue is the path since the last target change, a red border means the drone has left the view.

## Pin assignments

All in [`quartus/lqr_demo.qsf`](../quartus/lqr_demo.qsf), I/O standard 3.3-V LVTTL except the keys (3.3 V Schmitt trigger). CLK, KEY, SW, LEDR, HEX and GPIO are the same lines as in the main project; the sources are cited in [`lqr_fpga.qsf`](../quartus/lqr_fpga.qsf).

| Signal | FPGA pins (bit 0 first) | Source |
| --- | --- | --- |
| MAX10_CLK1_50 | P11 | [1] Table 3-2 |
| KEY[0..1] | B8, A7 | Table 3-3 |
| SW[0..9] | C10, C11, D12, C12, A12, B12, A13, A14, B14, F15 | Table 3-4 |
| LEDR[0..9] | A8, A9, A10, B10, D13, C13, E14, D14, A11, B11 | Table 3-5 |
| HEX0..HEX5 | see the `.qsf` | Table 3-6 |
| VGA_R[0..3] | AA1, V1, Y2, Y1 | Table 3-11 |
| VGA_G[0..3] | W1, T2, R2, R1 | Table 3-11 |
| VGA_B[0..3] | P1, T1, P4, N2 | Table 3-11 |
| VGA_HS, VGA_VS | N3, N1 | Table 3-11 |
| UART RX = GPIO[0], TX = GPIO[1] | V10, W10 | Table 3-7 |

GPIO[2..35] are high-impedance. Pins the design does not use (SDRAM, accelerometer, Arduino header) are inputs with weak pull-ups.

## Build result

Quartus Prime 25.1std.0 Lite, full compile on 2026-12-24: 0 errors, 0 critical warnings, 51 warnings.

| Item | Value |
| --- | --- |
| Worst setup slack at 50 MHz | **+4.107 ns** (slow 85 °C); +5.358 ns (slow 0 °C), +12.943 ns (fast 0 °C) |
| Worst hold slack | +0.090 ns (fast 0 °C) |
| Fmax, slow 85 °C | **62.92 MHz** |
| Unconstrained clocks, ports and paths | 0 |
| Logic elements | 9,626 / 49,760 (19 %) |
| Registers | 3,817, of which the 14 VGA outputs sit in I/O cells |
| Memory | 76,800 bits (flight path), 10 / 182 M9K |
| Embedded 9-bit multipliers | 20 / 288 |
| Pins | 121 / 360 |

Keys, switches, LEDs, displays, UART and VGA pins are cut from timing on purpose (reasons in [`lqr_demo.sdc`](../quartus/lqr_demo.sdc)). The warnings are of the kinds reviewed for the main project ([quartus_default.md](results/quartus_default.md#warnings-reviewed-45-total-none-affect-function-or-timing)): width truncation of constants, unused decimal points and segments tied off, the always-on UART output buffer, missing drive strength.

## How it was checked

No board was involved in any of this.

| Check | Result |
| --- | --- |
| Whole demo in simulation: power-up, targets, both kicks, controller off and on, slow motion, KEY0 ([`sim/test_demo.py`](../sim/test_demo.py)) | every tick equals the bit-exact twin, for the inputs the RTL used |
| Same `selftest` code as step 5, over the simulated serial line, 100 ticks | passes |
| Moving reference: at most 1.5 mm per tick, ends exactly on the target ([`sim/test_demo.py`](../sim/test_demo.py)) | every tick |
| 40 random sequences of target changes and kicks on the twin ([`tests/test_demo_flights.py`](../tests/test_demo_flights.py)) | all end within 1 mm of the target |
| PC and switches using the register bus in the same clock cycles | no access lost |
| Contact bounce shorter than the debounce time | ignored |
| VGA picture, 6 poses (upside down, several turns, off-screen) ([`sim/test_demo_vga.py`](../sim/test_demo_vga.py)) | all 307,200 pixels of each frame equal a separately written reference; sync widths match [1], Tables 3-9 and 3-10 |
| Pins, standards, files and board-safety settings ([`tests/test_quartus_demo.py`](../tests/test_quartus_demo.py)) | consistent |

Times are shortened in the simulation of the whole demo (tick every 200 clocks instead of 50,000, debounce 20 clocks). Not covered, because only a board can show it: the real monitor, switch contacts, the USB-serial link and the board's power.

## Waveforms

Simulated, like everything above. The full set is in [waveforms.md](waveforms.md#board-demo).

A read or write from the PC, as an oscilloscope or logic analyser on GPIO[0] and GPIO[1] should show it:

![UART bridge: write XREF0 = 0.5 m, then read it back](img/waves/uart_transactions.svg)

One VGA line. If a monitor reports no signal, compare HSYNC and VSYNC with this and with the [frame](waveforms.md#vga-frame):

![VGA: one line, 800 pixels at 25 MHz](img/waves/vga_line.svg)

## How it is built

`rtl/demo/de10lite_demo_top.v` wraps the unchanged `lqr_system` with the nonlinear drone (`PLANT = 1`).

- `demo_ctrl.v` turns switch changes into register writes and moves the reference to a new target at 1.5 mm per tick and axis (`RAMP`). The UART bridge cannot wait, so it always wins the bus and the board side retries.
- `demo_vga.v` draws the picture from one 50 MHz clock, without a PLL: pixels change every second clock (25 MHz). Rotation needs sin and cos once per frame (the project's CORDIC) and then only additions per pixel.
- `demo_hex.v` shows signed decimals.
- `MUL_LAT = 2` gives extra timing margin; results are identical for every setting.

The main project (`lqr_fpga`, top `de10lite_top`) is unchanged and is still the one behind the published timing and area numbers. `board_link.py --port COM5 selftest --plant 0` tests that build on a board.

## Record

| Item | Value |
| --- | --- |
| Date, board revision | |
| Quartus version, commit | |
| Step 3 as expected? | |
| Step 4: moves settle, LEDR4 stays off? | |
| Step 5: self-test output line | |
| Step 6: starts after power-up? | |

## Source

[1] Terasic, *DE10-Lite User Manual*, October 10, 2018: [PDF](https://eecs.engineering.oregonstate.edu/education/inventory_datasheets/P1533579709.pdf) (copy hosted by Oregon State University).

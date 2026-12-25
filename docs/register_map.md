# lqr_system register map

Host bus of `rtl/lqr_system.v` (implemented in `rtl/regfile.v`). In simulation cocotb drives
it directly (`sim/scenarios.py`: `bus_write`, `bus_read`); on the board a UART bridge fronts it.

## Bus protocol

- Synchronous to `clk`; 8-bit **word** address `addr`, 32-bit `wdata` / `rdata`.
- Write: `we` high for one cycle; the register changes on that rising edge.
- Read: `re` high for one cycle; `rdata` is registered on that rising edge and holds until the
  next read. Reads have no side effects.
- W-bit and WP-bit values read back **sign-extended** to 32 bits. A write keeps the low W bits
  (low WP bits for X0); higher bits are ignored.
- Unmapped addresses read 0 and ignore writes. Writes to read-only registers are ignored.

## Registers

| Addr | Name | Access | Reset | Format (W=18 build) | Notes |
|---|---|---|---|---|---|
| 0x00 | CTRL | RW | 0 | bits | bit0 RUN, bit1 STEP (self-clearing, one tick), bit2 SOFT_RESET (self-clearing), bit3 LOAD_X0 (self-clearing), bit4 COMMIT_PENDING (read-only) |
| 0x01 | STATUS | R/W1C | 0 | bits | sticky: bit0 err sat, bit1 out sat, bit2 clamp, bit3 plant sat, bit4 overrun |
| 0x02 | TICK_COUNT | R | 0 | unsigned 32 | ticks since reset / soft reset (wraps) |
| 0x03 | ID | R | `0x4C515201` | — | "LQR", version 1 |
| 0x10–0x1B | K[0..11] | RW | `LQR_K_RESET` | Q18.17 (W, FK) | shadowed; row-major, K[r][i] at 0x10 + 6·r + i |
| 0x20–0x25 | XREF[0..5] | RW | 0 | Q18.13 (W, FS) | shadowed; [px, pz, θ, vx, vz, ω] in m, m, rad, m/s, m/s, rad/s |
| 0x26–0x27 | UFF[0..1] | RW | `LQR_UFF` (m·g/2) | Q18.16 (W, FU) | shadowed; controller feed-forward thrust, N |
| 0x28 / 0x29 | UMIN / UMAX | RW | `LQR_UMIN` (0) / `LQR_UMAX` (F_max) | Q18.16 (W, FU) | shadowed; thrust clamp, N |
| 0x2A–0x2B | DIST[0..1] | RW | 0 | Q18.16 (W, FU) | thrust disturbance, N; applied for exactly one tick, then cleared |
| 0x2C | COMMIT | W | — | — | any write copies shadow → active at the next tick boundary (CTRL.COMMIT_PENDING = 1 until then) |
| 0x30–0x35 | X0[0..5] | RW | 0 | Q32.27 (WP, FP) | plant initial state, loaded by CTRL.LOAD_X0 |
| 0x38–0x3D | X[0..5] | R | 0 | Q32.27 (WP, FP) | plant state |
| 0x3E–0x3F | U[0..1] | R | 0 | Q18.16 (W, FU) | last thrusts (controller output after the clamp), N |

Q*n*.*f* = signed two's complement, *n* bits, *f* fraction bits: physical value = integer / 2^*f*.

### Field formats for other builds

The formats come from `model.formats.choose(W, WP)` (range analysis) and are written into
`rtl/gen/lqr_params.vh` by `python -m model.gen_params --W <W> --WP <WP>`:

| Class | Registers | Word | Fraction | Define |
|---|---|---|---|---|
| state / reference | XREF | W | FS | `LQR_FS` |
| gain | K | W | FK | `LQR_FK` |
| thrust | UFF, UMIN, UMAX, DIST, U | W | FU | `LQR_FU` |
| plant state | X0, X | WP | FP | `LQR_FP` |

```python
from model import formats
f = formats.choose(W=12, WP=32)   # Formats(W=12, FS=7, FK=11, FU=10, WP=32, FP=27, ...)
reg = round(value * 2**f.FS)      # e.g. XREF word for a value in metres
```

Default build (W=18, WP=32): FS=13, FK=17, FU=16, FP=27 (state range ±16, thrust ±2 N).
WP must be ≤ 32 (bus width).

## Behaviour

**Ticks.** A tick runs on a `tick_gen` pulse while CTRL.RUN=1 (every DIV clock cycles;
DIV=50 000 → Ts = 1 ms at 50 MHz) or once per CTRL.STEP write. Per tick:
`x_c = plant_to_ctrl(X)`, `(U, flags) = controller(x_c, active K/XREF/UFF/UMIN/UMAX)`,
`X = plant(X, U, DIST)`, exactly as `model.twin.run_loop`. A tick takes TICK_LATENCY + 1 cycles
from the STEP write to the `tick_done` pulse, with
`TICK_LATENCY = LAT_C + LAT_P + 3` with
`LAT_C = 12/N_MAC + MUL_LAT + 2 + (N_MAC >= 6 ? 1 : 0)` (the +1 is the TREE_LAT adder-tree
register stage for N_MAC >= 6) and, for PLANT=0, `LAT_P = 48 + MUL_LAT + 1` (60 for N_MAC=2,
MUL_LAT=0). For PLANT=1, LAT_P is the worst-case plant latency given below. Ticks are at least TICK_LATENCY + 1 cycles apart, so in RUN mode DIV must be
≥ TICK_LATENCY + 1 (61 by default); a tick pulse that arrives while a tick is running is
dropped and sets STATUS.OVERRUN. A STEP written during a tick waits for it to finish.

**Plant selection (build-time).** The plant is chosen by the `PLANT` parameter of `lqr_system`
(and `de10lite_top`), not by a register; the ID register is unchanged. `PLANT=0` (default) is
the linear plant above. `PLANT=1` closes the loop around `plant_nonlinear` (absolute thrusts
F = U + DIST, bit-exact with `twin_nl.nl_plant_step`). Then the plant time depends on the
angle (wrap steps), so TICK_LATENCY uses the worst case
`LAT_P = NRED + NC + 15` (NRED = 3, NC = 24: 42; the plant's 4-stage multiply pipeline is
fixed, so MUL_LAT does not change it) and a tick may
finish earlier: wait for `tick_done` / STATUS, do not count cycles. DIV >= TICK_LATENCY + 1 still
guarantees no overrun.

**CTRL.** RUN is a level (reads back). STEP and LOAD_X0 read back 1 while pending and clear
when consumed (STEP by the next tick, LOAD_X0 when the plant loads X0 — between ticks).
SOFT_RESET reads 0; writing it resets the sequencer, controller and plant (X = 0, U = 0),
clears STATUS, TICK_COUNT, armed DIST and older STEP/LOAD_X0 requests. The other bits of the
same write still apply, so `CTRL = SOFT_RESET | LOAD_X0` restarts from X0. Configuration
(K, XREF, UFF, UMIN, UMAX shadow and active values, a pending COMMIT, X0) is kept. The hard
reset input `rst` restores every register to its reset value.

COMMIT_PENDING (bit4) is read-only (written values are ignored); see Shadowing.

Every CTRL write sets RUN to bit0 of the written value. While running, OR in RUN when
requesting the other actions (`CTRL = RUN | STEP`, `RUN | LOAD_X0`, `RUN | SOFT_RESET`);
writing STEP, LOAD_X0 or SOFT_RESET alone stops RUN mode.

**Shadowing.** K, XREF, UFF, UMIN, UMAX writes go to shadow registers; reads return the shadow
value. A COMMIT write marks them pending and sets CTRL.COMMIT_PENDING (bit4); at the next tick
boundary (before the controller samples them) all are copied to the active registers in one
cycle and COMMIT_PENDING returns to 0. A COMMIT that lands after a tick has started applies
from the next tick. The copy takes whatever the shadow registers hold at that boundary, so:
after writing COMMIT, poll CTRL until bit4 reads 0 before writing any shadow register again.
A shadow write while bit4 = 1 can reach the next tick together with the rest of the set, so
that tick may use a mix of the committed set and the newer writes. Plain shadow writes do not
set bit4. Following this protocol, each tick uses one complete committed set.

![A new reference takes effect only at a tick boundary after COMMIT](img/waves/shadow_commit.svg)

*Simulated: XREF0 = 0.5 m is written, a tick runs without COMMIT and keeps the old value, then
COMMIT makes the next tick use it. More: [waveforms](waveforms.md#registers).*

**Reading X in RUN mode.** The six X registers are read one bus cycle each and the plant state
changes at every tick, so a multi-register read in RUN mode can span two ticks (some words
from one tick, some from the next). For a consistent snapshot, stop RUN and use STEP, or read
TICK_COUNT before and after the X reads and repeat them if it changed.

**DIST.** Writing DIST[i] arms it. At the next tick boundary both armed values are used for
that tick's plant input `u − u_hover + d`, then read back 0 (twin: `dist[tick]`). A DIST
written while a tick runs is armed for the following tick.

![A thrust disturbance acts for exactly one tick](img/waves/disturbance.svg)

**STATUS.** Sticky OR of each tick's controller flags (bits 0–2, same meaning as
`model.twin` / `lqr_core.flags`) and plant saturation (bit3), plus overrun (bit4). Writing 1
to a bit clears it; writing 0 leaves it. A flag set in the same cycle as the clear stays set.

![Overrun: a sample period of 50 cycles is too short for a 60-cycle tick](img/waves/overrun.svg)

*Simulated with DIV = 50: two of four tick pulses arrive during a tick, are dropped, and set bit 4,
which stays set until the write of 1.*

**Plant hover thrust.** The plant subtracts the physical hover thrust `LQR_UHOVER` (m·g/2), a
constant; UFF only changes the controller's feed-forward (ruling R1).

**plant_to_ctrl saturation is not flagged.** Converting X (WP, FP) to the controller's state
format (W, FS) rounds and saturates to W bits; that saturation sets no STATUS bit, because the
bit-exact twin has no flag for it. It can only occur when the plant state leaves the
controller's state range (±16 in state units for W=18), far outside the range-analysis
scenarios. Plant saturation itself (WP bits) is flagged in bit3.

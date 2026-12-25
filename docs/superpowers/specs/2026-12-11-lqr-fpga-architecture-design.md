# Fixed-Point LQR Controller on FPGA: Architecture Design

Date: 2026-12-11 · Status: approved by Eyad 2026-12-11 · Owner: Eyad

## 1. Intent and why

A fixed-point LQR (Linear Quadratic Regulator) state-feedback controller, written
in Verilog, targeting the Terasic DE10-Lite (Intel MAX 10, `10M50DAF484C7G`) and
built with Quartus. It is a **portfolio piece** that should read as real,
job-relevant control-hardware engineering, and it should be able to grow into a
**study of fixed-point effects** (word length, rounding, parallelism) on a
closed-loop controller.

There is **no physical board and no physical plant.** The plant is simulated:

- as RTL inside the design (controller and plant closed in a loop on-chip), and
- in a testbench / Python model that checks that loop.

"Done" therefore means: the design simulates correctly, matches a bit-exact
reference, and compiles in Quartus for the DE10-Lite device with resource and
timing reports showing it fits and meets the 50 MHz board clock.

A desktop **HMI** lets someone fly the simulated drone: change setpoints, kick it
with disturbances, retune Q/R, change word length, and see the result live. It
must be as functional as possible while staying easy and intuitive.

## 2. Goals, non-goals, anti-goals

**Goals**
- G1. Discrete-time LQR for a planar (2-D) quadrotor, in synthesizable Verilog-2001.
- G2. Fixed-point arithmetic with word length, fraction bits and MAC count as
  parameters, so the fixed-point study is a parameter sweep, not a rewrite.
- G3. On-chip plant model closed in a loop with the controller.
- G4. A Python "twin" that reproduces the RTL's arithmetic **bit for bit**, and
  tests proving the RTL matches it.
- G5. A Python desktop HMI with a live mode (twin) and an RTL mode (real Verilog
  via cocotb), overlaying results.
- G6. A clean Quartus compile for `10M50DAF484C7G` meeting 50 MHz, with reports
  committed or summarized.

**Non-goals (for now)**
- Programming or testing on real hardware.
- Solving the Riccati equation on the FPGA (gains are computed on the PC).
- A state estimator / Kalman filter: the controller assumes full state is
  measured (optional measurement noise can be injected in simulation).
- Full 3-D quadrotor (12 states, 4 inputs). Noted as a future extension.

**Anti-goals (failure even if it "works")**
- An HMI that silently disagrees with the hardware. The twin must be bit-exact
  and continuously checked, otherwise the HMI is a pretty lie.
- Hard-coded widths or magic constants scattered through RTL.
- A plant model so coarse that the study measures plant error instead of
  controller fixed-point error.

## 3. Constraints

- Device: MAX 10 `10M50DAF484C7G`: about 50K logic elements, 144 embedded 18×18
  multipliers, 50 MHz oscillator on the board
  ([Terasic DE10-Lite user manual](https://cw.fel.cvut.cz/wiki/_media/courses/b2m37mam/tutorials/dev_kits/de10-lite_user_manual.pdf)).
- Tools available to Eyad: Quartus, Questa/ModelSim, Icarus Verilog, MATLAB, Python.
- Environment (Claude's recommendation, accepted by Eyad): Python model, cocotb,
  Icarus and the HMI run in **WSL (Linux) on Eyad's Windows PC**; Quartus (and
  Questa, if used as second simulator) stay on Windows. The HMI's "Run in RTL"
  launches cocotb inside WSL. CI uses Linux too, so it matches.
- RTL language: Verilog (not SystemVerilog) for the synthesizable design, so it
  runs in Icarus and Quartus alike.
- Since there is no board, the top level must still drive real board pins so
  Quartus does not optimize the design away (see §6.6).

## 4. Approaches considered (HMI ↔ RTL coupling)

| | Approach | Trade-off |
|---|---|---|
| A | HMI drives the real RTL live through cocotb | What you see is the hardware, but HDL simulation is slow, so interaction lags |
| B | HMI runs a bit-exact Python twin; tests prove RTL = twin | Smooth and instant, but the live view is the twin, not the Verilog |
| **C** | **B as live mode + "RTL mode" that replays a scenario through the Verilog via cocotb and overlays it** | Responsive and provably matched; one extra layer of plumbing |

**Chosen: C** (Eyad, 2026-12-11).
cocotb drives Icarus and Questa from Python
([cocotb simulator support](https://docs.cocotb.org/en/stable/simulator_support.html)).

Plant choice: Eyad asked for a 2-D drone or double pendulum, whichever is more
relevant to real-world jobs; **planar quadrotor** was chosen (Claude's call,
accepted by Eyad). Rationale: drone flight control is an industry application,
and LQR on resource-limited flight hardware is studied in practice, e.g.
[arXiv:2105.14231](https://arxiv.org/pdf/2105.14231).

## 5. Plant model

Planar quadrotor in the x–z plane, two rotors at arm length `L`, thrusts `F1`, `F2`.

States `x = [px, pz, θ, vx, vz, ω]ᵀ` (6), inputs `u = [F1, F2]ᵀ` (2).

Nonlinear dynamics:

```
m·ẍ = −(F1+F2)·sin θ
m·z̈ =  (F1+F2)·cos θ − m·g
I·θ̈ =  L·(F1 − F2)
```

Linearized about hover (θ=0, F1=F2=m·g/2), in deviation variables
`δF = F − m·g/2`:

```
ẍ = −g·θ
z̈ = (δF1 + δF2)/m
θ̈ = L·(δF1 − δF2)/I
```

Discretize with zero-order hold at sample period `Ts` → `Ad (6×6)`, `Bd (6×2)`.
Gains from discrete LQR (`dlqr`) on the PC: `K (2×6)`.

- Physical parameters (`m`, `I`, `L`, thrust limits) and `Ts`: **builder's call**,
  from a cited small-quadrotor parameter set; documented in `model/params.py` with
  the source. Default `Ts = 1 ms` (Claude's call; to be checked against the chosen
  parameter set's closed-loop bandwidth).
- Control law with reference tracking and hover feed-forward:
  `u = u_ff − K·(x − x_ref)`, `u_ff = [m·g/2, m·g/2]`, then clamp to `[0, F_max]`.
- **Stage 1:** linear plant on-chip. **Stage 2:** nonlinear plant on-chip using a
  CORDIC sin/cos block (shows where LQR's linear assumption breaks).

## 6. Hardware architecture

```
            ┌────────────────────── lqr_system (one control tick every Ts) ────────────────────┐
 host bus ─►│ regfile: K, x_ref, u_ff, limits, disturbance, ctrl/status, state readback          │
            │      │                                                                           │
            │      ▼                                                                           │
            │  lqr_core ── u ──► plant_linear (stage 1) / plant_nonlinear (stage 2) ── x ──┐     │
            │      ▲                                                                       │     │
            │      └──────────────────────────── state register x[k] ◄─────────────────────┘     │
            │  tick_gen (Ts from 50 MHz)   sequencer (controller → plant → latch)                 │
            └─────────────────────────────────────────────────────────────────────────────────────┘
```

### 6.1 Fixed-point formats
- Signed two's complement. Default 18-bit words (one embedded multiplier per product).
- **Supported controller word length: 8 to 24 bits** (Claude's recommendation,
  accepted by Eyad). Words above 18 bits make each product span several embedded
  multipliers, so the multiplier is a parameterized, optionally pipelined module
  from the start (latency parameter), and the twin models any extra latency.
  The HMI word-length selector and the study sweep cover the same 8–24 range.
- Formats are **per signal class**, each a Verilog parameter pair (total, fraction):
  state, reference, gain, control output. Defaults are chosen by a Python range
  analysis and emitted into a generated include file (`rtl/gen/lqr_params.vh`).
- Products are 2·W bits for word length W; accumulator is 2·W + 3 guard bits
  (enough for 6 products without overflow). After accumulation: **round to nearest**,
  then **saturate** to the output format. Rounding mode is a parameter
  (nearest / truncate) so the study can compare.
- Overflow/saturation events raise sticky status flags readable over the bus.

### 6.2 `lqr_core`
- Computes `e = x − x_ref` (saturating), then `u = u_ff − K·e`, then clamps.
- `N_MAC` parameter (1, 2, 3, 6 or 12). Default 2: one MAC per output row, 6 cycles
  per step. At 50 MHz and `Ts = 1 ms` there are 50,000 cycles per step, so speed is
  never the constraint; `N_MAC` exists for the area/latency study.
- Handshake: `start` in, `done` out, outputs held until next `start`.

### 6.3 Plant blocks
- `plant_linear`: `x[k+1] = Ad·x[k] + Bd·(u[k] − u_ff + d[k])`, where `d` is the
  disturbance input. The controller outputs absolute thrust (after the clamp), and
  the linear plant works in deviation thrust, so `u_ff = m·g/2` per rotor is
  subtracted at the plant input (Claude's call, so clamping is still modelled). Uses **wider words than the controller** (parameter; default
  32-bit data (raised from 27 after measurement: at 27 bits plant-only error was 63 % of controller error), i.e. a cascade of multipliers, or exploit `Ad`'s sparsity), so the
  study measures controller error, not plant error. Exact width: builder's call,
  justified by showing plant-only error is well below controller-only error.
- `plant_nonlinear` (stage 2): forward-Euler or RK2 integration of the nonlinear
  equations at `Ts` (or a sub-step of it), with a CORDIC sin/cos.
- Both expose the same port interface so `lqr_system` selects one by parameter.

### 6.4 Sequencer and timing
- `tick_gen` divides 50 MHz to `Ts` (parameter). Simulation can also step on demand
  (bus "single step" command) so cocotb runs are not bound to real time.
- Per tick: `lqr_core` start → done → plant start → done → latch new state.

### 6.5 Register file / host bus
- Simple synchronous memory-mapped bus (`addr`, `wdata`, `we`, `rdata`), 32-bit
  data. Holds K, x_ref, u_ff, limits, disturbance, control (run/stop/step/reset/
  plant select), status (overflow flags, tick counter), and state/output readback.
- In simulation cocotb drives this bus directly. On hardware it would be fronted
  by a UART bridge (see 6.6). Register map: builder's call, documented in
  `docs/register_map.md`.

### 6.6 Board top (`de10lite_top`)
- Wraps `lqr_system` with real DE10-Lite pins: `MAX10_CLK1_50`, `KEY` (reset),
  `SW` (e.g. select displayed state), `HEX0–5` (display a selected state value),
  `LEDR` (status/overflow flags), and a UART bridge on Arduino/GPIO pins to the
  host bus. This keeps all logic observable so Quartus keeps it, and makes the
  design ready if a board is ever available.
- Pin assignments from the Terasic DE10-Lite System Builder / manual.

## 7. Software

- `model/`: Python. Plant parameters, linearization, ZOH discretization, `dlqr`
  (python-control), float reference simulation, **bit-exact fixed-point twin**
  (integer arithmetic mirroring the RTL's formats, rounding and saturation),
  range analysis, generator for `rtl/gen/lqr_params.vh` and initial gain values.
- `matlab/`: cross-check of K and closed-loop response against the Python result.
- `hmi/`: Python desktop app (PySide6 + pyqtgraph; builder may substitute an
  equivalent if justified). One window:
  - left: animated drone in the x–z plane with target marker;
  - centre: live plots of states, thrusts, and fixed-vs-float error;
  - right: controls: setpoint (click-to-set on the canvas), disturbance kick,
    Q/R sliders (recompute K live), word-length and rounding selectors, plant
    linear/nonlinear, start/pause/reset;
  - "Run in RTL" button: replays the current scenario through the Verilog via
    cocotb and overlays RTL traces, flagging any mismatch with the twin.
  - Export run data (CSV) for the study.

## 8. Verification

1. **Unit tests (cocotb, Icarus by default, Questa as a second simulator):**
   fixed-point helpers, `lqr_core` for each `N_MAC`, plant blocks, regfile.
   Every output compared **bit-exactly** against the twin, with randomized and
   edge-case inputs (saturation, max/min values).
2. **Closed-loop scenarios:** hover hold, x and z step, disturbance kick, thrust
   saturation, nonlinear large-angle case. Pass = RTL equals twin bit-for-bit
   over the whole run, and the twin stays within a stated tolerance of the float
   reference.
3. **Quartus:** compile `de10lite_top` for `10M50DAF484C7G`; Timing Analyzer
   meets 50 MHz; record LE / multiplier / memory usage. The default configuration
   must meet timing. For the study, a scripted flow (`quartus_sh` driven from
   Python) compiles each swept configuration and parses the reports; timing at
   non-default settings is reported, and pipelining is added only where a swept
   configuration fails (Claude's call).
4. **CI:** GitHub Actions runs the Icarus + cocotb suite and Python tests on push.
5. **Fixed-point study (later):** sweep word length, fraction bits, rounding mode,
   `N_MAC`; measure RMS state error vs float, stability boundary, resource use.

## 9. Repository layout

```
rtl/            synthesizable Verilog (+ rtl/gen/ generated params)
sim/            cocotb tests and scenarios
model/          Python model, twin, gain design, generators
matlab/         cross-checks
hmi/            desktop HMI
quartus/        .qpf/.qsf, pin assignments, timing constraints (.sdc)
docs/           design docs, register map, results
```

## 10. Build stages

1. Model, gains, twin (Python), MATLAB cross-check.
2. `lqr_core` + unit tests.
3. `plant_linear`, sequencer, regfile, closed-loop tests.
4. `de10lite_top`, Quartus project, timing and resource reports.
5. HMI live mode (twin).
6. HMI RTL mode (cocotb).
7. `plant_nonlinear` with CORDIC.
8. Fixed-point study and write-up.

Status (2026-12-25): all eight stages are done and on `main`. This page is the approved design of 2026-12-11; where the build differs, the [design rationale](../../DESIGN_RATIONALE.md) and the [register map](../../register_map.md) describe the result. Added since: the [fixed-point effects study](../../results/fxp_effects.md), a stand-alone [board demo](../../bring_up.md) and a [paper](../../paper/main.pdf). Still open: a run on a real board.

Update 2026-12-21: the Quartus sweep showed the nonlinear plant failing 50 MHz at `MUL_LAT = 0`, so, per §8 item 3, `plant_nonlinear` got its own fixed 4-stage multiply pipeline (branch `feature/pipelined-nonlinear-plant`; see `docs/DESIGN_RATIONALE.md` ADR-5).

## 11. Left to the builder

Physical parameters and their source, exact `Ts`, default Q/R, per-signal Q-format
defaults (from range analysis), plant word width, register map, UART baud rate,
HMI widget details, CI specifics.

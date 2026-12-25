# Design Rationale

This document explains why the controller, plant and hardware are built the way they are. Every number in it is either read from a file in this repository (cited inline) or recomputed from those files with the snippet in [Appendix A](#appendix-a-reproducing-the-derived-numbers). Q formats use the repository's convention `Q(total).(frac)`: `Q18.13` is an 18-bit signed two's-complement word with 13 fraction bits, so its range is $[-2^{4}, 2^{4})$ and its LSB is $2^{-13}$.

---

## 1. Physical system modeling and governing equations

### 1.1 Plant, states and constants

The plant is a planar (x–z) quadrotor: two "rotors", each standing for the pair of Crazyflie motors on one side of the roll axis (`model/params.py`).

$$
x = \begin{bmatrix} p_x & p_z & \theta & v_x & v_z & \omega \end{bmatrix}^\top, \qquad
u = \begin{bmatrix} F_1 & F_2 \end{bmatrix}^\top
$$

| Symbol | Identifier (`model/params.py`) | Value | Origin |
| --- | --- | --- | --- |
| $m$ | `PARAMS["m"]` | 0.027 kg | Crazyflie 2.0 datasheet takeoff weight |
| $I$ | `PARAMS["I"]` | 1.66 × 10⁻⁵ kg·m² | Förster 2015, $I_{xx}$ (roll axis) |
| $L$ | `PARAMS["L"]` | $0.046\sin 45^\circ = 0.03253$ m | Greiff 2017 arm length, projected on the roll axis (X layout) |
| $F_{\max}$ | `PARAMS["F_max"]` | 0.31943 N per planar rotor | 2 × Förster thrust fit at `cmd = 65535` |
| $g$ | `PARAMS["g"]` | 9.81 m/s² | standard gravity, 3 significant digits |
| $T_s$ | `PARAMS["Ts"]` | 0.001 s | design choice (§1.4) |

Hover thrust per rotor is $u_{\text{hover}} = mg/2 = 0.13244$ N, so $F_{\max}/u_{\text{hover}} = 2.41$ (thrust-to-weight 2.4). The full source quotes are in the comment block of `model/params.py`.

### 1.2 Nonlinear dynamics

`model/plant.py::nonlinear_deriv` implements

$$
\begin{aligned}
m\,\ddot p_x &= -(F_1 + F_2)\sin\theta \\
m\,\ddot p_z &= (F_1 + F_2)\cos\theta - mg \\
I\,\ddot\theta &= L\,(F_1 - F_2)
\end{aligned}
$$

The rotors only ever push ($F_j \ge 0$), and the commanded thrust is clamped to $[0, F_{\max}]$ (`LQR_UMIN = 0`, `LQR_UMAX = 18'h051c6` in `rtl/gen/lqr_params.vh`, i.e. $20934 \cdot 2^{-16} = 0.31943$ N).

### 1.3 Linearization

Operating point: hover, $\theta = 0$, $v = 0$, $\omega = 0$, $F_1 = F_2 = mg/2$. In deviation inputs $\delta F_j = F_j - mg/2$, `model/plant.py::continuous` gives

$$
A = \begin{bmatrix}
0&0&0&1&0&0\\
0&0&0&0&1&0\\
0&0&0&0&0&1\\
0&0&-g&0&0&0\\
0&0&0&0&0&0\\
0&0&0&0&0&0
\end{bmatrix},\quad
B = \begin{bmatrix}
0&0\\0&0\\0&0\\0&0\\ \tfrac1m&\tfrac1m\\ \tfrac LI&-\tfrac LI
\end{bmatrix},\quad
C = I_6,\quad D = 0_{6\times2}
$$

$C = I_6$ and $D = 0$ are exactly what `discretize` passes to `scipy.signal.cont2discrete`: the controller assumes full-state measurement (no estimator is a stated non-goal in the architecture spec, §2).

Two structural facts drive later decisions:

- **$A$ is nilpotent** ($A^4 = 0$). Every open-loop eigenvalue is at $s = 0$ (a chain of integrators), so there is no fast open-loop mode and no stiffness.
- **The input splits into collective and differential channels.** $\delta F_1 + \delta F_2$ drives only $p_z$; $\delta F_1 - \delta F_2$ drives $\theta$, and $\theta$ drives $p_x$ through $-g$. The LQR gains inherit this (§2.2).

### 1.4 Discretization and choice of $T_s$

The controller output is held constant by the hardware between ticks (`lqr_core` holds `u_flat` until the next `done`), so a zero-order hold is not an approximation for the linear model, it is what the hardware does. Because $A$ is nilpotent the ZOH series terminates, and the matrices computed by `cont2discrete(..., method="zoh")` are exactly

$$
A_d = e^{AT_s} = I + AT_s + \tfrac12 A^2T_s^2 + \tfrac16 A^3T_s^3,\qquad
B_d = \sum_{k=0}^{3} \frac{A^k T_s^{k+1}}{(k+1)!}\,B
$$

with the nonzero off-diagonal entries

$$
A_d:\; T_s \;(=10^{-3}),\quad -gT_s \;(-9.81\times10^{-3}),\quad -\tfrac12 gT_s^2 \;(-4.905\times10^{-6}),\quad -\tfrac16 gT_s^3 \;(-1.635\times10^{-9})
$$

$$
B_d:\; \tfrac{T_s}{m}\;(0.03704),\;\; \tfrac{T_s^2}{2m}\;(1.852\times10^{-5}),\;\; \tfrac{T_sL}{I}\;(1.9595),\;\; \tfrac{T_s^2L}{2I}\;(9.797\times10^{-4}),\;\; -\tfrac{gT_s^3L}{6I}\;(-3.204\times10^{-6}),\;\; -\tfrac{gT_s^4L}{24I}\;(-8.01\times10^{-10})
$$

These match the Python output and the MATLAB `c2d` result to $8.5\times10^{-22}$ ($A_d$) and $2.2\times10^{-16}$ ($B_d$) (`matlab/check_gains.m`, result block).

**Why $T_s = 1$ ms (`DIV = 50000` in `rtl/tick_gen.v` / `rtl/lqr_system.v`).** The closed-loop poles of $A_d - B_dK$, mapped to $s = \ln z / T_s$:

| $z$ | $s$ (rad/s) | Mode |
| --- | --- | --- |
| 0.99742 | −2.58 | slowest, sets the spectral radius 0.9974239 (same value as `matlab/check_gains.m`) |
| 0.99731 | −2.69 | |
| 0.99338 ± 0.00327j | −6.64 ± 3.29j ($\zeta = 0.90$) | |
| 0.98990 | −10.15 | |
| 0.91216 | −91.94 (14.6 Hz) | fastest |

- **Sampling vs bandwidth.** $\omega_s = 2\pi/T_s = 6283$ rad/s is 68× the fastest closed-loop pole. The ZOH behaves like a half-sample delay; at the fastest pole its phase lag is $\omega T_s/2 = 91.9 \times 10^{-3}/2 = 0.046$ rad ($2.6^\circ$). The continuous eigenvalues of $A - BK$ with the same $K$ ($-87.05, -6.64\pm3.29j, -10.08, -2.69, -2.58$) are within 6 % of the discrete ones, so the loop behaves as a continuous design would.
- **Cost on the FPGA.** One tick uses `TICK_LATENCY + 1 = 61` clock cycles of the 50,000 available at 50 MHz (`rtl/lqr_system.v` header; `docs/register_map.md`). Throughput is never the constraint.
- **What sampling faster would cost.** As $T_s \to 0$ the poles crowd towards $z = 1$ and the small entries of $A_d, B_d$ shrink as $T_s^3$ and $T_s^4$. At 1 ms the smallest are already sub-LSB-scale even at 32 bits (§4.6). 1 ms is fast enough for a 2.6° hold penalty and slow enough that the plant constants still quantize usefully in `Q32.30`.

### 1.5 Nonlinear plant integration

`model/nonlinear.py::step_float` (float reference) and `model/twin_nl.py::nl_plant_step` / `rtl/plant_nonlinear.v` (bit-exact pair) hold the thrust over the tick and evaluate the acceleration $a_k = f(x_k, F_k)$ at the start of the tick:

$$
\Delta v = T_s\,a_k,\qquad p_{k+1} = p_k + T_s\left(v_k + \tfrac12\Delta v\right),\qquad v_{k+1} = v_k + \Delta v
$$

This is the exact solution for constant acceleration over the tick. $\ddot\theta = L(F_1-F_2)/I$ really is constant over a tick, so $(\theta, \omega)$ are integrated exactly, and at $\theta = 0$ the $z$ and $\theta$ chains equal the ZOH linear plant (`model/nonlinear.py` docstring). The only approximation is freezing $\sin\theta, \cos\theta$ for 1 ms. `tests/test_nonlinear.py::test_discretization_close_to_rk4` bounds it against a 20-substep RK4 (`step_rk4`) on a thrust-saturating 1 m step: peak error 1.4 × 10⁻³ rad in $\theta$, 4 × 10⁻⁴ m in $p_x$. An explicit scheme is safe here: the open-loop plant has no stable fast mode, and the fastest closed-loop pole gives $|\lambda| T_s = 0.092$, far inside any explicit-method stability region.

In fixed point the step is coded with the constants `LQR_NL_KTM` ($T_s/m$, frac `LQR_NL_FTM = 35`), `LQR_NL_TG` ($T_s g$, frac `FP`), `LQR_NL_KTLI` ($T_sL/I$, frac 30) and `LQR_NL_KTS` ($T_s$, frac 40). The fraction of each is the largest that fits 32 bits (`model/twin_nl.py::make_nl_consts`).

---

## 2. Control law and tuning

### 2.1 Discrete control law, exactly as implemented

The float law (`model/plant.py::simulate_float`) is

$$
u_k = \operatorname{clamp}\!\big(u_{ff} - K(x_k - x_{\text{ref}}),\; 0,\; F_{\max}\big),\qquad u_{ff} = \tfrac{mg}{2}\mathbf 1
$$

The linear plant receives $u_k - u_{\text{hover}} + d_k$. The controller outputs absolute thrust and the plant subtracts the physical hover thrust (`uhover_flat`, tied to `LQR_UHOVER`), so the clamp at 0 and $F_{\max}$ is modeled in deviation coordinates too.

The integer law is `model/twin.py::ctrl_step` and `rtl/lqr_core.v`, bit for bit:

$$
\begin{aligned}
e_i &= \operatorname{sat}_W\!\big(x_{c,i} - x_{\text{ref},i}\big) && \text{frac } F_S\\
\text{acc}_r &= \textstyle\sum_{i=0}^{5} K_{ri}\, e_i && \text{exact, frac } F_K + F_S\\
v_r &= \operatorname{sat}_W\!\big(\operatorname{rs}(\text{acc}_r,\; F_K + F_S - F_U)\big) && \text{frac } F_U\\
u_r &= \operatorname{clamp}\!\big(\operatorname{sat}_W(u_{ff,r} - v_r),\; u_{\min},\; u_{\max}\big)
\end{aligned}
$$

$\operatorname{rs}(v, s)$ is `model/fixed.py::round_shift`: $\lfloor (v + 2^{s-1}) / 2^s \rfloor$ for `nearest` (half toward $+\infty$), $\lfloor v/2^s\rfloor$ for `trunc`. With the defaults the shift is `SH = FK + FS - FU = 17 + 13 - 16 = 14` (`localparam SH` in `lqr_core.v`). The controller sees the plant state through `plant_to_ctrl`: $x_{c,i} = \operatorname{sat}_W(\operatorname{rs}(x_{p,i},\, F_P - F_S))$, a 14-bit right shift from `Q32.27` to `Q18.13`.

There is no observer and no integrator: the controller is a static, memoryless map from $(x, x_{\text{ref}})$ to $u$. This is why §4 has no observer or windup failure modes in the controller itself.

### 2.2 Weights and the resulting gains

Bryson's rule, $Q_{ii} = 1/x_{\max,i}^2$, $R_{jj} = 1/u_{\max,j}^2$, with `_X_MAX` and `_U_MAX` in `model/params.py`. The file records the limits as design choices; the last column checks each one against the model's own numbers.

| Quantity | $x_{\max}$ / $u_{\max}$ | Weight | Reasoning |
| --- | --- | --- | --- |
| $p_x, p_z$ | 0.20 m | 25 | tightest weights: position is what the loop is for, and 20 cm is about twice the 92 mm motor-to-motor diagonal |
| $\theta$ | 0.35 rad (≈ 20°) | 8.16 | keeps the loop where $\sin\theta \approx \theta$: $\sin 0.35 = 0.343$, a 2 % linearization error |
| $v_x, v_z$ | 0.50 m/s | 4 | |
| $\omega$ | 3.0 rad/s | 0.111 | loosest weight: one tick of 1 N differential thrust already changes $\omega$ by 1.96 rad/s ($B_d$ row 6), so attitude corrections need room in rate |
| $\delta F_j$ | 0.10 N | $R_{jj} = 100$ | 75 % of hover thrust: a typical correction stays above the 0 N clamp, which sits only 0.132 N below hover |

`model/gains.py::design` calls `control.dlqr(Ad, Bd, Q, R)`:

$$
K = \begin{bmatrix}
-0.33498 & 0.35131 & 0.37799 & -0.20921 & 0.17097 & 0.02629\\
\phantom{-}0.33498 & 0.35131 & -0.37799 & \phantom{-}0.20921 & 0.17097 & -0.02629
\end{bmatrix}
$$

MATLAB `dlqr` agrees to $5.94\times10^{-13}$ absolute (`matlab/check_gains.m`). The structure reflects §1.3: the $p_z, v_z$ columns are equal in both rows (collective thrust), and the $p_x, \theta, v_x, \omega$ columns are equal and opposite (differential thrust). The largest gain magnitude, 0.378, sets the gain format (§3, ADR-1).

The HMI can retune $Q$ and $R$ with five log sliders. `model/formats.py::choose(..., K=)` then repeats the range analysis with the new gains, and refuses gains whose closed loop is unstable ($\rho(A_d - B_dK) \ge 1$) or diverges under the thrust clamp (`DIVERGE_LIMIT = 100`). `tests/test_formats_k.py::test_infeasible_K_rejected` and `test_K_diverging_under_clamp` cover both cases.

---

## 3. Architectural Decision Records

### ADR-1: Per-signal-class Q formats from a range analysis, default W = 18

**Context.** One word length for everything would waste bits: the state reaches ±6.6, the gains stay under 0.38 and the thrusts under 0.82 (`formats.range_maxima()` over `RANGE_SCENARIOS`: a 1 m step in $p_x$ and $p_z$ with the thrust clamp active, and a ±0.1 N differential kick for 20 ms). The MAX 10 multiplier is natively 18 × 18 (architecture spec §3, §6.1).

**Alternatives considered.**
1. One global format for all signals: simple, but it must fit the ±13 state range, so the gains would lose 4 fraction bits (`Q18.13` instead of `Q18.17`).
2. Hand-picked formats: they break the moment Q/R or W change, and the spec's anti-goal list forbids "magic constants scattered through RTL".
3. **Range analysis per signal class, emitted into `rtl/gen/lqr_params.vh`.**

**Decision and trade-off.** The code chooses the formats, so they follow W and the gains. `model/formats.py::_frac_signal` picks the largest $F$ with $\text{HEADROOM}\cdot\max|s|\cdot 2^F \le 2^{W-1}-1$, `HEADROOM = 2.0`. At `W = 18`:

| Class | max abs value | × 2 | Format | Range | LSB |
| --- | --- | --- | --- | --- | --- |
| state / ref / error | 6.573 | 13.15 | `Q18.13` (`LQR_FS 13`) | ±16 | 1.22 × 10⁻⁴ |
| gain $K$ | 0.378 | 0.756 | `Q18.17` (`LQR_FK 17`) | ±1 | 7.63 × 10⁻⁶ |
| thrust $u, u_{ff}, d$ | 0.819 | 1.64 | `Q18.16` (`LQR_FU 16`) | ±2 N | 1.53 × 10⁻⁵ N |
| plant state | 6.573 | 13.15 | `Q32.27` (`LQR_FP 27`) | ±16 | 7.45 × 10⁻⁹ |
| $A_d$, $B_d$ (constants) | 1.0, 1.959 | no headroom | `Q32.30` (`LQR_FA`, `LQR_FB 30`) | ±2 | 9.31 × 10⁻¹⁰ |

The constants get no headroom (`_frac_const`) because they never change at run time. $B_d$'s largest entry $T_sL/I = 1.959$ is what limits `FB` to 30. `choose` also enforces the shift-direction invariants the RTL relies on: $F_P \ge F_S$, $F_K + F_S \ge F_U$, $F_B + F_U \le F_A + F_P$ (`tests/test_twin.py::test_formats_match_rtl_plan_shifts`).

The default is W = 18 because it is the widest word that still maps each product onto one 18 × 18 multiplier. `docs/results/quartus_sweep.md` measures the step: 12 nine-bit multiplier elements at W ≤ 18 and 22 at W = 20 (N_MAC = 2). It also sits far above the accuracy floor: the loop settles from W = 9–11, and at W = 18 the worst RMS position error against float is 5.0 × 10⁻⁵ m (`docs/results/fxp_study.md`, findings 4 and 6). The price of the 2× headroom is one bit of resolution per class. In return, a 1 m step with the clamp active never saturates, and the 3 m step shows what happens when the analysis is exceeded (§4.7). The fixed-point effects study measures what that bit is worth (`docs/results/fxp_effects.md`, E5): at W = 18, giving the thrust format one more fraction bit lowers the worst RMS error of the four converging scenarios only 1.05×, one more state fraction bit already clips the measured state in those scenarios, and two more gain fraction bits no longer fit K. So the headroom costs little accuracy here, and it is what lets the HMI retune gains without a new format.

### ADR-2: Exact accumulation, a single rounding point, saturation instead of wrap

**Context.** A W × W product is 2W bits. Rounding after each product would add six independent rounding errors per output. Letting a narrowing wrap would turn a small overshoot into a sign flip of the thrust command.

**Alternatives considered.**
1. Round each product to W bits, then accumulate in W bits: smallest, six roundings, overflow-prone.
2. **Accumulate exactly, round and saturate once.**
3. Accumulate exactly and wrap on output: no saturation logic, but catastrophic on overflow.

**Decision and trade-off.** `lqr_core` accumulators are `AW = 2*W + 3 = 39` bits. Each $|K_{ri}e_i| \le 2^{2W-2}$, so a row sum is below $6\cdot2^{2W-2} < 2^{2W+1}$, which needs $2W+2$ signed bits; 39 leaves one spare. Every narrowing goes through `rtl/fxp_round_sat.v`. It extends by one bit (`EXT = IN_W + 1`) so that the $+2^{S-1}$ rounding add cannot itself overflow, shifts, and clamps to $[-2^{W-1}, 2^{W-1}-1]$ when the discarded top bits are not all equal. The saturation events are not hidden: `flags` bit 0 (error saturated), bit 1 ($v_r$ or $u_{ff}-v_r$ saturated) and bit 2 (clamp active) are ORed into the sticky `STATUS` register every tick (`rtl/regfile.v`). The plant does the same at 68 bits (`AW = 2*WP + 4` in `plant_linear.v`, with the bound written out in its header).

Rounding mode is a parameter (`LQR_ROUND`, `LQR_PROUND`) because it is a measurable trade-off. Round-to-nearest costs one adder per narrowing. At W = 18 truncation costs about 3.3 bits of accuracy in hover_offset (1.06 × 10⁻⁵ m vs 1.04 × 10⁻⁴ m RMS), and it raises the minimum converging W to 11 in every scenario (`docs/results/fxp_study.md`, finding 3). The cost is not a fixed number of bits: averaged over the four converging scenarios and both plants it is 1.6 bits at W = 12, 2.6 at W = 18 and 3.6 at W = 20 ([paper](paper/main.pdf), Section VI). Floor truncation has a mean error of $-\tfrac12$ LSB, which is a bias, not noise. It accumulates through the integrator chain of $A_d$. The fixed-point effects study checks this quantitatively (`docs/results/fxp_effects.md`, E3): that mean, pushed through the closed loop, predicts the measured pz offset within 10 % at every W from 8 to 24 (W = 18: 1.15 × 10⁻⁴ m predicted, 1.16 × 10⁻⁴ m measured), so truncation's extra error is this bias. Round-half-up has zero mean except at exact ties. Nearest is therefore the default. The two modes are independent, so the plant can round differently from the controller: the HMI has a *Plant rounding* box next to *Controller rounding*, and `scripts/fxp_study.py --pmode trunc` reruns the study with a truncating plant, into its own output folder.

![Round-to-nearest against truncation, and saturation](img/waves/round_sat.svg)

*`fxp_round_sat` in simulation, on a small format: both roundings, ties and saturation.*

### ADR-3: Time-multiplexed MACs (`N_MAC = 2`) instead of a fully parallel dot product

**Context.** $u = u_{ff} - Ke$ is 12 multiplies. A tick has 50,000 cycles available, so latency is irrelevant to the control loop; area and timing are not.

**Alternatives considered.**
1. `N_MAC = 12`: all products at once, then a balanced adder tree (registered, `TREE_LAT = 1`, so round/saturate starts from a register).
2. `N_MAC = 1`: one multiplier, 12 cycles.
3. **`N_MAC = 2`: one MAC per output row, 6 products each.**

**Decision and trade-off.** `lqr_core` supports N_MAC ∈ {1, 2, 3, 6, 12} with `LATENCY = 12/N_MAC + MUL_LAT + 2 + TREE_LAT`: 8 cycles at the default and 4 at N_MAC = 12. Because the partial sums are exact (ADR-2), N_MAC changes cycle counts only, never results (`sim/test_lqr_system.py::test_system_nmac12` checks bit-exactness). Measured cost of going from 2 to 12 MACs on the current RTL: +584 to +1,646 LEs and +10 to +70 nine-bit multiplier elements (`docs/results/quartus_sweep.md`). Four cycles saved out of 50,000 are worth none of that, so I kept 2 as the default. The linear plant takes the same view: one 32 × 32 multiplier, 48 products issued row-major in 49 cycles (`plant_linear.v`), instead of a 6 × 8 array.

![Inside the controller: twelve products on two multipliers](img/waves/lqr_core.svg)

*The default controller step in simulation. The same step with `N_MAC = 12` is in the [waveforms](waveforms.md#controller-n_mac--12): 6 cycles with `MUL_LAT = 2`, same result.*

### ADR-4: A wider plant (`WP = 32`) than the controller

**Context.** The study must measure the controller's fixed-point error. If the plant were simulated at the controller's width, the plant's own rounding would dominate the measurement (the spec's third anti-goal).

**Alternatives considered.**
1. Plant at W bits: cheapest, but it measures the wrong thing.
2. 27-bit plant: tried first. Plant-only error was 63 % of the controller error (architecture spec §6.3).
3. **32-bit plant.**

**Decision and trade-off.** `LQR_WP 32` with `Q32.27` state and `Q32.30` constants. `WP` is capped at 32 by the 32-bit host bus that reads and writes `X0` and `X` (`WP_MAX` in `model/formats.py`), and must be at least `W + 2` because $du = u - u_{\text{hover}} + d$ adds three W-bit terms. The plant-only baseline (float controller, integer plant) is at most 8.2 × 10⁻⁷ m RMS position error, at most 3.4 % of the W = 18 controller error (`docs/results/fxp_study.md`, finding 8; `tests/test_twin.py::test_plant_error_below_controller_error` asserts < 10 %). The cost is a 32 × 32 product in the plant, which was on the nonlinear plant's critical path until that plant was pipelined (ADR-5). It is also why the error curves flatten at W = 22–24, where controller error falls to the plant's own floor (finding 8, caveat). `scripts/fxp_study.py --WP <n>` reruns the study with a narrower plant (W up to WP − 2), each setting in its own output folder, to measure that floor directly.

### ADR-5: Multiplier pipelining (`MUL_LAT`) and timing closure at 50 MHz

**Context.** `quartus/lqr_fpga.sdc` constrains one clock, `clk50` at 20 ns, with `derive_clock_uncertainty`. Asynchronous inputs pass through 2-FF synchronizers and are cut with `set_false_path`, as are the human-speed outputs, so the only timed paths are internal.

**Alternatives considered.**
1. Combinational multipliers everywhere (`MUL_LAT = 0`): fewest cycles and registers.
2. **A latency parameter on `rtl/fxp_mul.v`** (input + output register at `MUL_LAT = 2`, which Quartus can pack into the embedded multiplier's own registers), enabled where timing needs it.
3. Lower the clock with a PLL: gives up the board clock for no throughput reason.

**Decision and trade-off.** The default linear build closes timing with `MUL_LAT = 0`: +1.074 ns setup slack, Fmax 52.84 MHz at slow 1200 mV 85 °C, 5,391 LEs (`docs/results/quartus_default.md`). `MUL_LAT = 2` would add +3.2 ns of margin for 171 more registers and 4 more cycles per tick, so it stays off there. The nonlinear plant is different: every one of its 12 `MUL_LAT = 0` builds fails (−10.36 to −13.14 ns). The worst path, `dvz_r` → `xn0_r` in `plant_nonlinear` (−11.74 ns, 31.6 ns data delay at W = 18), is the multiply → round → add → saturate state update, not the CORDIC. With `MUL_LAT = 2` all 12 pass (+2.95 to +5.23 ns) (`docs/results/quartus_sweep.md`). That first gave the rule "build `PLANT=1` only with `MUL_LAT=2`". The latency is modeled in every block's `LATENCY` and the system waits on `done` handshakes, so turning on pipelining never changes a result bit.

**Follow-up: a pipelined nonlinear plant.** Tying the plant's timing to the controller's `MUL_LAT` was a workaround, and with `MUL_LAT = 2` the plant still put the multiplier, rounding, post-op and saturation of all seven products in series (each product took 3 cycles, `n_w + NC + 23` per step). `plant_nonlinear` now has its own fixed pipeline: stage I selects the operands (including $h = x_v + \mathrm{rs}(\Delta v, 1)$) into the multiplier's input register, stage M multiplies into its output register (the pair Quartus can place in the embedded multiplier), stage R does the rounding shift, stage Y the post-op (negate, $-T_s g$, $x_p +$) and saturation. A product issued in cycle $m$ can be used by an op issued in cycle $m+4$, so the seven ops follow a fixed schedule that only waits on true data dependences (cycles 0, 1, 4, 5, 6, 8, 9 for $S_m$, $\Delta\omega$, $\Delta v_x$, $\Delta v_z$, $\theta'$, $p_x'$, $p_z'$). A step now takes `n_w + NC + 15` cycles for every `MUL_LAT` (42 worst case at WP = 32), between the old `MUL_LAT = 0` (`+ 9`) and `MUL_LAT = 2` (`+ 23`) figures. Every stage is no longer than what already met timing in the `MUL_LAT = 2` builds (stages M and R+Y were one cycle each there). Measured on 2026-12-21 (24 compiles, `docs/results/quartus_sweep.md`): every nonlinear build meets 50 MHz, +0.831 to +4.554 ns at `MUL_LAT = 0` and +3.030 to +5.099 ns at `MUL_LAT = 2`. At W = 18, N_MAC = 2, `MUL_LAT = 0` the worst path is now the controller's MAC (`lqr_core` `cnt` → `a1`, +1.884 ns), and the plant's own worst path has +4.814 ns. So the rule "`PLANT=1` only with `MUL_LAT=2`" is retired; `MUL_LAT` is again only a controller margin knob. Bit-exactness is unchanged and tested: `sim/test_plant_nonlinear.py` checks every step's state, flag and exact cycle count against `model/twin_nl.py`, and a deliberately wrong schedule (issuing $\Delta v_x$ one cycle before $S_m$ is ready) makes it fail.

![The nonlinear plant's multiply phase: seven operations through one multiplier](img/waves/nonlinear_pipeline.svg)

*The fixed schedule in simulation, from `scripts/waveforms.py`. More: [waveforms](waveforms.md#plants).*

---

## 4. Edge cases and verification

### 4.1 Bit-exactness as the verification backbone

Every arithmetic step has one contract, the integer Python twin (`model/twin.py`, `model/twin_nl.py`), whose docstrings list the exact operation order. Each RTL block is checked against it with cocotb on Icarus: `sim/test_lqr_core.py::matches_twin_random` and `matches_twin_random_gains`, `sim/test_plant_linear.py::matches_twin_random`, `sim/test_plant_nonlinear.py::matches_twin_random` and `sim/test_cordic.py::matches_twin_random`. The closed loop is checked tick by tick for W = 8 … 24 with both plants in `sim/test_study_rtl.py` (`LQR_SWEEP=1`: 34 passed, `docs/results/fxp_study.md`). This is what lets a twin-only study (340 runs) describe the hardware. `scripts/check_generated.py` (run in CI) makes sure the committed `lqr_params.vh` and `sim/vectors/default.json` are the W = 18 generator output, so the twin and RTL constants cannot drift apart.

### 4.2 Two's-complement wrap-around

**Failure mode:** an over-range sum silently wraps to the opposite sign. **Prevention:** no narrowing in the datapath truncates bits. Each goes through `fxp_round_sat` (ADR-2), the accumulator widths are proven sufficient in the `lqr_core.v` and `plant_linear.v` headers, and `plant_nonlinear.v` sizes every intermediate (`PW = 2*WP+1`, pre-saturation `EW = PW+2`) so that nothing wraps before the final saturation. The adder tree for N_MAC ≥ 6 may wrap in intermediate terms, but the comment in `lqr_core.v` states why that is harmless: the true sum fits `AW` bits, and modular addition gives the right final result. **Tests:** `sim/test_fxp.py::round_sat_random_and_edges`, `mul_random_and_edges`; `sim/test_lqr_core.py::error_saturates_at_extremes`; `sim/test_plant_linear.py::saturates`, `sim/test_plant_nonlinear.py::saturates`.

### 4.3 Rounding bias at ties

`model/fixed.py::round_shift` and `fxp_round_sat` both round half toward $+\infty$ (add $2^{S-1}$, then arithmetic shift). Python's `>>` and Verilog's `>>>` are both floor shifts on signed values, so negative ties match exactly. `tests/test_fixed.py::test_round_negative_half` and `sim/test_fxp.py::round_negative_half` pin that case, because it is where a sign-magnitude or `/`-based model would disagree with the RTL.

### 4.4 Quantization limit cycles

**Observed:** below the minimum word length the loop stays bounded but does not settle. At W = 8, hover_offset has a steady-state $\theta$ RMS of 0.037 rad (linear) and 0.029 rad (nonlinear), against 3.8 × 10⁻⁵ and 4.8 × 10⁻⁵ rad at W = 18 (`docs/results/fxp_study.md`, finding 5; plots `fxp_study/theta_large_angle_W18.png` vs `theta_large_angle_Wmin.png`). No tested word length made a converging scenario unbounded.

**Cause, from the numbers.** It is signal quantization, not gain quantization. With the quantized gains, the closed-loop spectral radius $\rho(A_d - B_d K_q)$ is 0.997444 at W = 8 against 0.997424 for float $K$ (Appendix A), even though the smallest gain $K_{05} = 0.02629$ quantizes to 0.02344 (−11 %) at `FK = 7`. The linear stability margin barely moves. What changes is the resolution of the signals:

| W | state LSB $2^{-F_S}$ | thrust LSB $2^{-F_U}$ | min converging W (nearest) |
| --- | --- | --- | --- |
| 8 | 0.125 m | 0.0156 N | – |
| 9 | 0.0625 m | 0.0078 N | 9 (step_xz, kick, large_step, linear) |
| 10 | 0.031 m | 0.0039 N | 10 (hover_offset linear; all nonlinear) |
| 11 | 0.0156 m | 0.0020 N | 11 (large_angle linear) |

The pass threshold is 2 cm. It is crossed in the same W range where the state LSB falls through 2 cm: a state quantizer with a 6–12 cm step creates a dead band the linear law cannot resolve. Because the controller has no internal state (§2.1), there is no recursive controller filter that could sustain a limit cycle on its own. The cycle exists only through the loop, so it is bounded by the plant dynamics. At W = 8 there is an extra effect: the hover feed-forward quantizes to 0.125 N (−7.4 mN). In the nonlinear plant, which compares absolute thrust with gravity, that alone gives a 2.1 cm sag (`ff_only_pz_offset = -0.0212` m, finding 7). The linear plant subtracts the same quantized value as `u_hover`, so there it cancels.

The fixed-point effects study (`docs/results/fxp_effects.md`) tests this account. E1 switches each controller quantizer on alone: the state quantizer gives at least 2× the error of either other one at every W from 8 to 12 in all four converging scenarios. E2 confirms the gain side analytically (no pole moves by more than 0.014). E4 runs the loop at rest for 12 s: with truncation $p_z$ stops exactly one state LSB off (32 of 34 plant and W cases), and with round-to-nearest $\theta$ oscillates by about one LSB with a 0.5–1.0 s period, so the cycle scales with $2^{-F_S}$. E3 also shows a limit of the textbook white-noise model of rounding at this sample rate: each error has the right size, but positions move less than one LSB per tick, so successive errors are correlated and the model underestimates the error 9.5× at W = 12.

### 4.5 Actuator saturation and windup

There is no integral state, so there is no integrator to wind up. The nonlinearity that remains is the thrust clamp $[0, F_{\max}]$, and it is active in normal operation: a 1 m step saturates the thrust (`tests/test_nonlinear.py::test_discretization_close_to_rk4` comment). This is why the range analysis runs the clamped float loop and not the linear one. It also leads to a separate rejection: gains that are linearly stable can still diverge once the clamp is active, so `formats._range_maxima` treats any run exceeding `DIVERGE_LIMIT = 100` as divergent. Clamp events set `STATUS` bit 2.

### 4.6 Coefficient quantization at small $T_s$

At `FA = FB = 30` the large entries of $A_d, B_d$ quantize to better than 6 × 10⁻⁵ relative. The two smallest do not: $-gT_s^3/6 = -1.635\times10^{-9}$ becomes −2 LSB (+13.9 %), and $-gT_s^4L/(24I) = -8.01\times10^{-10}$ becomes −1 LSB (+16.3 %) (Appendix A). Both are third- and fourth-order coupling terms: with $|\omega| \le 6.57$ (the range-analysis maximum), the $A_d$ error is $0.139 \times 1.635\times10^{-9} \times 6.57 \approx 1.5\times10^{-9}$ m per tick in $p_x$. The plant-only baseline (≤ 8.2 × 10⁻⁷ m RMS, §ADR-4) measures the total effect of all plant quantization, these terms included. This is the concrete form of the $T_s$ trade-off in §1.4: halving $T_s$ would divide these entries by 8 and 16.

### 4.7 Exceeding the range analysis: the 3 m step

`large_step` (3 m in $p_x$) is deliberately outside `RANGE_SCENARIOS`. On the linear plant, $\omega$ peaks at 27.2 rad/s against the ±16 plant range, so the error floor of 0.0205 m from W = 13 up is set by plant format saturation (66 saturated ticks), not by W. On the nonlinear plant the float LQR loop itself fails (max |state| 71.9): the drone flips, which is the limit of a controller designed on a model linearized at hover (`docs/results/fxp_study.md`, finding 9). Both are flagged, not hidden: plant saturation sets `STATUS` bit 3.

### 4.8 Angle handling in the nonlinear plant

The CORDIC (`rtl/cordic_sincos.v`, `NC = 24` iterations, `FC = WP - 2 = 30`) only converges for $|z| \le \pi/2$. `plant_nonlinear` therefore wraps $\theta$ into $[-\pi, \pi]$ (at most `NRED = 3` steps of ±`LQR_NL_TWO_PI` at WP = 32) and folds it into $[-\pi/2, \pi/2]$, negating $\cos$ when folded. `LQR_NL_TWO_PI` is the rounded $2\pi$, one LSB above `PI << 1`, so the reduced angle is unique. The CORDIC gain $\prod_i (1+2^{-2i})^{-1/2}$ is folded into the start value `LQR_NL_CINV`, so no multiplier is needed after the rotation. **Tests:** `tests/test_twin_nl.py::test_cordic_accuracy` (error < $2^{-22}$ over 2,001 angles in $[-\pi/2, \pi/2]$), `test_reduce_angle_edges`, and `sim/test_plant_nonlinear.py::nl_angle_edges`.

![Nonlinear plant step from a pitch of 8.5 rad: wrap, fold, CORDIC, multiply](img/waves/plant_nonlinear.svg)

*One wrap and one fold in simulation. The CORDIC iterations are in the [waveforms](waveforms.md#cordic).*

### 4.9 Run-time reconfiguration hazards

- **Torn gain updates.** If the host rewrote $K$ while a tick read it, one tick could mix old and new gains. `K`, `XREF`, `UFF`, `UMIN`, `UMAX` are written to shadow registers and copied to the active set only on a `COMMIT` at a tick boundary (`rtl/regfile.v`). Tests: `sim/test_lqr_system.py::shadow_update_atomic`, `commit_pending`.
- **Tick overrun.** If `DIV` < `TICK_LATENCY + 1`, a tick pulse arriving mid-tick is dropped and sets `STATUS.OVERRUN` (bit 4) instead of corrupting the sequence (`rtl/lqr_system.v`). Tests: `tick_latency`, `tick_rate`.

Both cases are drawn cycle by cycle in the [waveforms](waveforms.md#registers).

### 4.10 Where to check each claim

| Claim | Script / test | Artifact |
| --- | --- | --- |
| Gains, $A_d$, $B_d$ | `matlab/check_gains.m` | result block in the file |
| RTL = twin, every block | `python -m pytest sim -q` | CI (`.github/workflows/ci.yml`) |
| RTL = twin, closed loop, W = 8 … 24 | `LQR_SWEEP=1 pytest sim/test_study_rtl.py` (other settings: `LQR_STUDY_WP`, `LQR_STUDY_PMODE`, `LQR_STUDY_MODES`) | `docs/results/fxp_study.md` |
| Error vs W, rounding mode, min W | `python scripts/fxp_study.py --jobs 4 --rtl --out docs/results/fxp_study` (other plant settings: `--WP …` `--pmode …`, one folder each) | `fxp_study.md`, `results.csv`, `rms_pos_vs_W.png` |
| Error sources, gain quantization, noise model, limit cycles, Q-point allocation | `python scripts/fxp_effects.py --jobs 4 --rtl` | `docs/results/fxp_effects.md`, `fxp_effects/*.csv`, `*.png` |
| RTL = twin with hand-shifted fraction bits | `cd sim && pytest test_effects_rtl.py` | `docs/results/fxp_effects.md` |
| Plant error ≪ controller error | `tests/test_twin.py::test_plant_error_below_controller_error`, `tests/test_twin_nl.py::test_nl_plant_error_below_controller_error` | `fxp_study/baseline.csv` |
| Timing and area, default | `quartus_sh -t build.tcl` | `docs/results/quartus_default.md` |
| Timing and area, 48 configurations, and 24 again with the pipelined nonlinear plant | `scripts/quartus_sweep.py` | `docs/results/quartus_sweep.md`, `quartus_sweep.csv`, `quartus_sweep_pipelined.csv` |
| Board demo: every tick = twin, every VGA pixel = reference, timing (not run on a board) | `sim/test_demo.py`, `sim/test_demo_vga.py`, `tests/test_demo_flights.py`; `quartus_sh -t build_demo.tcl` | `docs/bring_up.md` |
| Numbers, tables and plots in the paper | `python scripts/paper_assets.py`, `tests/test_paper.py` | `docs/paper/` |
| Cycle counts and handshakes, cycle by cycle | `python scripts/waveforms.py`, `tests/test_waveforms.py` | `docs/waveforms.md` |
| Every part, every kind of case: RTL = twin, flight vs float, STATUS flags, cycle counts, injected faults caught | `python scripts/verification_evidence.py --jobs 4 --pytest --hmi` | `docs/verification/README.md` |

---

## Appendix A: Reproducing the derived numbers

The closed-loop poles (§1.4), the quantized-gain spectral radii and LSBs (§4.4) and the $A_d/B_d$ quantization errors (§4.6) are not stored in any results file. They come from the repository's own functions (run from the repo root with `requirements.txt` installed):

```python
import numpy as np
from model import params as P, plant, gains, formats
from model.fixed import quantize

p = P.PARAMS
A, B = plant.continuous(p)
Ad, Bd = plant.discretize(A, B, p["Ts"])
K = gains.design(Ad, Bd, P.Q_DEFAULT, P.R_DEFAULT)

z = np.linalg.eigvals(Ad - Bd @ K)
print("poles z:", z, " s:", np.log(z.astype(complex)) / p["Ts"])
print("continuous eig(A-BK):", np.linalg.eigvals(A - B @ K))

for W in range(8, 25):
    f = formats.choose(W)
    Kq = np.array([[quantize(k, f.qk)[0] * 2.0**-f.FK for k in row] for row in K])
    print(W, f, "rho =", max(abs(np.linalg.eigvals(Ad - Bd @ Kq))))

f = formats.choose(18)
for name, M in (("Ad", Ad), ("Bd", Bd)):
    for (i, j), v in np.ndenumerate(M):
        if v:
            q = quantize(v, f.qa if name == "Ad" else f.qb)[0] * 2.0**-30
            print(name, i, j, v, "rel err", (q - v) / v)
```

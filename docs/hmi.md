# HMI user guide

The HMI is a desktop app for flying the simulated planar quadrotor. In **live mode** it runs
the bit-exact Python twin of the Verilog (`model/twin.py`), so every number you see is the
number the RTL would compute for the same inputs. A float reference (orange ghost drone, and
the error plot) runs alongside with the same gains, so the fixed-point error is visible live.

![HMI live mode](img/hmi_live.png)

## Install and start (WSL, Ubuntu)

    . .venv/bin/activate
    pip install -r requirements.txt -r requirements-hmi.txt
    python -m hmi

On Windows 11 the window opens through WSLg. Qt needs a few system libraries; if PySide6
reports a missing `libEGL.so.1` or `libxkbcommon`, install them:

    sudo apt install libegl1 libgl1 libxkbcommon0 libfontconfig1 libdbus-1-3

## Window

| Area | What it shows / does |
| --- | --- |
| Left: drone view | The drone in the x–z plane (drawn 4× its real 6.5 cm size), thrust arrows (controller thrust plus any kick, full length = F_max), a 2 s trail, the float-reference drone as an orange dotted bar, and the target circle. **Left-click anywhere** to move the target. |
| Left, below: readout | Current state of the twin next to the float reference, the thrusts, and the gain matrix K with its stored format. |
| Centre: plots (last 10 s) | Position px, pz with dashed references; pitch angle θ; rotor thrusts with the 0 and F_max limits; and \|fixed point − float\| position error on a log axis. |
| Right: controls | See below. |
| Status bar | Time, tick, speed, word length and rounding (one mode when controller and plant agree, else `ctrl … / plant …`), segment count. |

### Controls

| Control | Effect |
| --- | --- |
| Run / Pause, Reset | Pause the clock; reset to hover at the origin (keeps W, both rounding modes and tuning). |
| Speed | 0.25×–4× real time (Ts = 1 ms, so 1× is 1000 controller ticks per second). |
| Target px, pz, Go | Same as clicking: the reference is clamped to the arena (px −2..2 m, pz −1..2 m) and to what the state format can hold. |
| Disturbance | Adds a thrust kick of the chosen strength to both rotors for 20 ms: *Push left/right* is differential (it tilts the drone, so it is pushed sideways), *Gust up/down* is common-mode. Kicks that overlap add up. |
| LQR tuning | Five log sliders (×0.01 to ×100) multiplying the Bryson's-rule defaults in `model/params.py`: position, angle, velocity and rate weights in Q, thrust effort R. K is recomputed with `dlqr` on release. A retune that cannot work is refused with the reason, and the sliders spring back: for example position ×100 with R ×0.01 is stable as a linear system but diverges once the thrust clamp is active. |
| Plant | *Linear* (the on-chip linear plant). *Nonlinear* is greyed out: the live view and *Run in RTL* use the linear plant; the nonlinear plant is covered by the RTL tests and the word-length study. |
| Word length | Controller word length W (8–24 bits; the plant stays 32 bits). |
| Controller rounding | Round-to-nearest or truncate inside the controller (`LQR_ROUND`): the error, output and plant-to-controller narrowings. |
| Plant rounding | Round-to-nearest or truncate inside the simulated plant (`LQR_PROUND`), set independently of the controller, for example to see what a truncating plant model adds to the error. |
| Format readout | The Q formats in use (Q*n*.*f* = *n* bits, *f* fraction bits) and the largest gain word against the word's limit. |
| Flag lamps | Sticky saturation flags, same bits as the RTL `STATUS` register: error saturated, controller output saturated, thrust clamped, plant state saturated. *Clear* resets them. The clamp lamp lighting on a 1 m step is normal: the LQR asks for more thrust than a rotor has, and the clamp limits it to 0..F_max. |
| Export CSV | All ticks since the last reset, in physical units, with the formats of each segment in `#` comment lines (pandas: `pd.read_csv(path, comment="#")`). `flags` is that tick's bitmask: 1 error sat, 2 output sat, 4 clamp, 8 plant sat. |

### Keyboard

Space run/pause · R reset · arrow keys move the target by 0.1 m · A / D push left / right ·
W / S gust up / down · Ctrl+E export. The single keys go to the app only when the focused
widget does not use them: arrow keys in a spin box or on a slider change that widget. Click
the drone view to give the keys back to the app.

## Formats follow the gains

The fixed-point formats are chosen by a range analysis (`model/formats.py`): the float closed
loop is run on a 1 m step and a kick, and each signal class gets the most fraction bits that
still fit its largest value times a headroom of 2. A retune changes K, so the range analysis
is run again with the new K (`formats.choose(W, K=K)`). If the gains fit the current formats,
only K changes. If they need other formats (for example R ×0.01 makes the largest gain about
3.4, so the gain format drops from Q18.17 to Q18.14), the HMI starts a new **segment**.

On real hardware the formats are fixed when the bitstream is built, so a format change means a
rebuild; that is why the HMI counts it as a new segment.

## Segments

A segment is a stretch of flight with constant formats: its formats, its constants, its
starting plant state and every setpoint change, retune and kick, tick by tick. A change of
word length, controller rounding or plant rounding, or a retune that needs new formats, starts
a new segment from the
current physical state, so the flight continues. Each segment can be replayed exactly
(`hmi.engine.replay_segment`), and *Run in RTL* replays it through the Verilog.

## Run in RTL (hardware check)

The live view is the Python twin. *Run in RTL* (panel "Hardware check") shows that the twin is
telling the truth about the Verilog:

1. The live run pauses, and the last 1–30 s of the current segment (default 5 s) are cut into
   a job: formats, constants, the plant state, reference and gains at the first tick, and
   every setpoint change, retune and kick in the window (`hmi/rtl_replay.py`).
2. A generated `lqr_params.vh` with that segment's formats (including `LQR_ROUND` and
   `LQR_PROUND`, so both rounding modes match the segment) is written next to the job, and
   `lqr_system` (the real RTL, linear plant) is built with Icarus and run by cocotb
   (`hmi/rtl_tb.py`) in a separate process, so the window stays responsive. The testbench
   drives the register bus as a host would: XREF/K shadow writes plus COMMIT at the tick
   boundary, DIST for one tick, CTRL.STEP per tick (docs/register_map.md).
3. Each tick's plant state, thrusts and STATUS flags from the RTL are compared with the twin.
   The RTL traces are overlaid on the plots as magenta dots.

The verdict reads `bit-exact: N of N ticks match (W, rounding, N_MAC, MUL_LAT)` in green, or
`MISMATCH at t = … (tick k): field …` in red with the first differing value. A mismatch would
mean the twin and the RTL disagree, which the test suite is there to prevent; it is shown, never
hidden. A run that fails (no `iverilog`, a build error) shows the end of the error output.

*N_MAC* (multiply-accumulate units: 1, 2, 3, 6 or 12; 6 and 12 add a registered adder
tree, so a tick takes one cycle more than 12/N_MAC alone suggests) and *Multiplier latency* (0–2 pipeline
registers) change the hardware's area and latency, not its arithmetic, so every choice must
give the same, bit-exact result. Icarus runs about 450 ticks per second in a test container,
so 5 s of flight takes roughly 11 s plus a couple of seconds of build. Jobs are written to
`build/hmi_rtl/` (git-ignored; safe to delete). *Cancel* stops a run; resetting the flight
while a run is going discards its result.

The same replay works without the GUI:

```python
from hmi.engine import Engine
from hmi import rtl_replay as R
e = Engine(); e.set_setpoint(1.0, 0.5); e.step(2000)
win = R.last_window(e.segment, 1.0)
print(R.compare(win, R.run_job(R.write_job(win, "build/hmi_rtl/manual"))))
```

## What the error plot measures

The float reference uses the float gains, the exact hover thrust, the unquantized reference
and the same (quantized) kicks, and it restarts from the twin's state at the start of each
segment. The plot therefore shows the error from fixed-point arithmetic in the controller and
plant, including the quantization of K, the reference and the state. At small word lengths
the reference quantization alone can be visible.

"""Qt-free simulation engine behind the HMI.

The engine flies the planar quadrotor on the bit-exact twin (model.twin) and, alongside it, on
a float reference with the same gains, setpoints and disturbances, so the HMI can show the
fixed-point error live.

A run is recorded as a list of *segments*. Within a segment the fixed-point formats never
change, which is exactly what one RTL build can replay (Plan 3). A segment holds its formats,
its constants at the start, the initial plant state, and per-tick events, keyed by the tick
offset in the segment:

    "x_ref": 6 words (W, FS)    new reference, committed at that tick boundary   (XREF+COMMIT)
    "K":     2x6 words (W, FK)  new gains, committed at that tick boundary       (K+COMMIT)
    "dist":  2 words (W, FU)    thrust disturbance for that tick only            (DIST)

These have the same semantics as the RTL register file (docs/register_map.md). A change of
word length, controller or plant rounding mode, or a retune whose gains need other formats
starts a new segment from the current physical state.
"""
import dataclasses
from dataclasses import dataclass, field

import numpy as np

from model import formats, gains, params, plant, twin
from model.fixed import quantize

WP = 32
TS = params.PARAMS["Ts"]
ARENA = {"px": (-2.0, 2.0), "pz": (-1.0, 2.0)}    # metres, setpoint limits
TUNE_MIN, TUNE_MAX = 0.01, 100.0
HISTORY = 20000                                   # ticks kept for the live plots (20 s)
STATE_NAMES = ("px", "pz", "theta", "vx", "vz", "omega")


@dataclass(frozen=True)
class Tuning:
    """Multipliers on the Bryson's-rule defaults params.Q_DEFAULT / params.R_DEFAULT."""
    q_pos: float = 1.0      # px, pz
    q_ang: float = 1.0      # theta
    q_vel: float = 1.0      # vx, vz
    q_rate: float = 1.0     # omega
    r: float = 1.0          # both thrusts

    def Q(self) -> np.ndarray:
        m = np.array([self.q_pos, self.q_pos, self.q_ang, self.q_vel, self.q_vel, self.q_rate])
        return params.Q_DEFAULT * m[:, None]          # Q_DEFAULT is diagonal

    def R(self) -> np.ndarray:
        return params.R_DEFAULT * self.r

    def in_range(self) -> bool:
        return all(TUNE_MIN <= v <= TUNE_MAX for v in dataclasses.astuple(self))


@dataclass
class Segment:
    fmt: formats.Formats
    consts: twin.Consts            # constants at the start of the segment
    x0_p: list                     # plant state words (WP, FP) at the start
    x_ref0: list                   # reference words (W, FS) at the start
    start_tick: int
    events: dict = field(default_factory=dict)
    # per tick, same meaning as twin.run_loop: plant state *before* the tick, thrusts, flags
    x_p: list = field(default_factory=list)
    u: list = field(default_factory=list)
    flags: list = field(default_factory=list)
    # per tick, for export: float reference state (before the tick), d words, x_ref words
    x_float: list = field(default_factory=list)
    d: list = field(default_factory=list)
    x_ref: list = field(default_factory=list)

    @property
    def n_ticks(self) -> int:
        return len(self.u)


class History:
    """Ring buffer of the last `size` ticks in physical units, for the live plots."""
    COLS = {"t": 1, "x": 6, "x_float": 6, "x_ref": 6, "u": 2, "d": 2, "flags": 1}

    def __init__(self, size: int = HISTORY):
        self.size = size
        self._buf = {k: np.zeros((size, n)) for k, n in self.COLS.items()}
        self._n = 0                     # total pushed

    def push(self, **row):
        i = self._n % self.size
        for k, v in row.items():
            self._buf[k][i] = v
        self._n += 1

    def clear(self):
        self._n = 0

    def __len__(self):
        return min(self._n, self.size)

    def arrays(self, last: int = None) -> dict:
        """Ordered copies of the buffer (oldest first); only the newest `last` rows if given."""
        n = len(self) if last is None else min(len(self), int(last))
        start = self._n - n
        idx = (np.arange(start, self._n) % self.size)
        out = {k: b[idx] for k, b in self._buf.items()}
        out["t"] = out["t"][:, 0]
        out["flags"] = out["flags"][:, 0].astype(int)
        return out


class Engine:
    def __init__(self, W: int = 18, mode: str = "nearest", tuning: Tuning = Tuning(),
                 pmode: str = "nearest"):
        self.p = params.PARAMS
        A, B = plant.continuous(self.p)
        self.Ad, self.Bd = plant.discretize(A, B, self.p["Ts"])
        self.u_ff = self.p["m"] * self.p["g"] / 2
        self.last_error = None
        if not tuning.in_range():
            raise ValueError(f"tuning multipliers must be in {TUNE_MIN}..{TUNE_MAX}")
        self.tuning = tuning
        self.K_float = gains.design(self.Ad, self.Bd, tuning.Q(), tuning.R())
        self.W, self.mode, self.pmode = W, mode, pmode
        self.fmt = formats.choose(W, WP, mode, pmode, K=self.K_float)
        self.consts = twin.make_consts(self.fmt, self.Ad, self.Bd, self.K_float, self.p)
        self.history = History()
        self.segments = []
        self.reset()

    # ------------------------------------------------------------------ state
    @property
    def segment(self) -> Segment:
        return self.segments[-1]

    @property
    def x_phys(self) -> np.ndarray:
        """Twin plant state in physical units."""
        return np.array(self._x_p, float) / 2.0 ** self.fmt.FP

    @property
    def sticky_flags(self) -> int:
        return self._sticky

    def clear_flags(self):
        self._sticky = 0

    def reset(self):
        """Hover at the origin, zero reference, no pending kicks; keeps W, roundings and tuning."""
        self.tick = 0
        self.x_ref_phys = np.zeros(6)
        self._dist = {}                  # absolute tick -> [d1, d2] newtons
        self._sticky = 0
        self.history.clear()
        self.segments = []
        self._start_segment(np.zeros(6))

    def _start_segment(self, x_phys):
        f = self.fmt
        if self.segments:
            old = self.segments[-1]
            # an event logged after the last tick of the closing segment is never used there;
            # the new segment's consts / x_ref0 already hold it
            old.events.pop(old.n_ticks, None)
            if old.n_ticks == 0:          # back-to-back reformats: drop the empty segment
                self.segments.pop()
        self._x_p = [_q(v, f.qp) for v in x_phys]
        self._x_f = np.array(self._x_p, float) / 2.0 ** f.FP
        self.x_ref_phys = self._clamp_ref(self.x_ref_phys)
        self._x_ref_w = [_q(v, f.qs) for v in self.x_ref_phys]
        self.segments.append(Segment(fmt=f, consts=self.consts, x0_p=list(self._x_p),
                                     x_ref0=list(self._x_ref_w), start_tick=self.tick))

    def _event(self, key, value):
        self.segment.events.setdefault(self.segment.n_ticks, {})[key] = value

    # --------------------------------------------------------------- commands
    def ref_limit(self) -> float:
        """Largest |reference| the state format holds with the range-analysis headroom."""
        f = self.fmt
        return ((1 << (f.W - 1)) - 1) / formats.HEADROOM / 2.0 ** f.FS

    def _clamp_ref(self, x_ref):
        x_ref = np.array(x_ref, float)
        lim = self.ref_limit()
        for i, key in ((0, "px"), (1, "pz")):
            lo, hi = ARENA[key]
            x_ref[i] = min(max(x_ref[i], lo, -lim), hi, lim)
        return x_ref

    def set_setpoint(self, px: float, pz: float) -> tuple:
        """New position reference from the next tick on; returns the (clamped) value used."""
        self.x_ref_phys = self._clamp_ref([px, pz, 0, 0, 0, 0])
        self._x_ref_w = [_q(v, self.fmt.qs) for v in self.x_ref_phys]
        self._event("x_ref", list(self._x_ref_w))
        return float(self.x_ref_phys[0]), float(self.x_ref_phys[1])

    def kick(self, d1: float, d2: float, ticks: int = 20):
        """Add [d1, d2] N of thrust disturbance to each of the next `ticks` ticks."""
        for k in range(self.tick, self.tick + int(ticks)):
            cur = self._dist.setdefault(k, [0.0, 0.0])
            cur[0] += float(d1)
            cur[1] += float(d2)

    def set_tuning(self, t: Tuning) -> bool:
        """Recompute K for the new Q/R. False (and last_error set) if rejected."""
        try:
            if not t.in_range():
                raise ValueError(f"tuning multipliers must be in {TUNE_MIN:g}..{TUNE_MAX:g}")
            K = gains.design(self.Ad, self.Bd, t.Q(), t.R())
            f = formats.choose(self.W, WP, self.mode, self.pmode, K=K)
            c = twin.make_consts(f, self.Ad, self.Bd, K, self.p)
        except Exception as e:          # dlqr failure, infeasible formats, K does not fit
            self.last_error = f"retune rejected: {e}"
            return False
        self.last_error = None
        self.tuning, self.K_float = t, K
        if f == self.fmt:
            self.consts = c
            self._event("K", [list(r) for r in c.K])
        else:
            self._switch(f, c)
        return True

    def set_word_length(self, W: int) -> bool:
        """New controller word length from the next tick (new segment). False if rejected."""
        return self._reformat(int(W), self.mode, self.pmode)

    def set_mode(self, mode: str) -> bool:
        """Controller rounding "nearest" or "trunc" (new segment). False if rejected."""
        return self._reformat(self.W, mode, self.pmode)

    def set_pmode(self, pmode: str) -> bool:
        """Plant rounding "nearest" or "trunc", independent of the controller's (new segment).
        False if rejected."""
        return self._reformat(self.W, self.mode, pmode)

    def _reformat(self, W, mode, pmode) -> bool:
        try:
            f = formats.choose(W, WP, mode, pmode, K=self.K_float)
            c = twin.make_consts(f, self.Ad, self.Bd, self.K_float, self.p)
        except ValueError as e:
            self.last_error = f"format change rejected: {e}"
            return False
        self.last_error = None
        self.W, self.mode, self.pmode = W, mode, pmode
        self._switch(f, c)
        return True

    def _switch(self, f, c):
        x = self.x_phys
        self.fmt, self.consts = f, c
        self._start_segment(x)

    # ------------------------------------------------------------------- run
    def step(self, n: int = 1):
        f, seg = self.fmt, self.segment
        lsb_x, lsb_u, lsb_s = 2.0 ** -f.FP, 2.0 ** -f.FU, 2.0 ** -f.FS
        for _ in range(int(n)):
            dphys = self._dist.pop(self.tick, None)
            d = [0, 0] if dphys is None else [_q(v, f.qu) for v in dphys]
            if any(d):
                self._event("dist", list(d))
            x_p = self._x_p
            x_c = twin.plant_to_ctrl(x_p, f)
            u, fl = twin.ctrl_step(x_c, self._x_ref_w, self.consts, f)
            x_next, psat = twin.plant_step(x_p, u, d, self.consts, f)
            fl |= twin.FLAG_PLANT_SAT if psat else 0
            # float reference with the same reference and (quantized) disturbance
            dn = np.array(d, float) * lsb_u
            xf = self._x_f
            uf = np.clip(self.u_ff - self.K_float @ (xf - self.x_ref_phys), 0.0, self.p["F_max"])
            seg.x_p.append(x_p)
            seg.u.append(u)
            seg.flags.append(fl)
            seg.x_float.append(xf)
            seg.d.append(d)
            seg.x_ref.append(self._x_ref_w)
            self.history.push(t=self.tick * TS, x=np.array(x_p, float) * lsb_x, x_float=xf,
                              x_ref=np.array(self._x_ref_w, float) * lsb_s, u=np.array(u, float) * lsb_u, d=dn,
                              flags=fl)
            self._x_f = self.Ad @ xf + self.Bd @ (uf - self.u_ff + dn)
            self._x_p = x_next
            self._sticky |= fl
            self.tick += 1

    # ---------------------------------------------------------------- export
    def export_csv(self, path):
        cols = (["tick", "t", "seg"] + list(STATE_NAMES) + ["px_ref", "pz_ref", "F1", "F2",
                "d1", "d2", "flags"] + [f"{s}_float" for s in STATE_NAMES])
        with open(path, "w") as fh:
            for i, s in enumerate(self.segments):
                fh.write(f"# segment {i}: start_tick={s.start_tick} {s.fmt}\n")
            fh.write(",".join(cols) + "\n")
            for i, s in enumerate(self.segments):
                f = s.fmt
                for k in range(s.n_ticks):
                    tick = s.start_tick + k
                    row = [tick, f"{tick * TS:.3f}", i]
                    row += [f"{v / 2.0 ** f.FP:.9g}" for v in s.x_p[k]]
                    row += [f"{v / 2.0 ** f.FS:.9g}" for v in s.x_ref[k][:2]]
                    row += [f"{v / 2.0 ** f.FU:.9g}" for v in s.u[k] + s.d[k]]
                    row += [s.flags[k]] + [f"{v:.9g}" for v in s.x_float[k]]
                    fh.write(",".join(str(v) for v in row) + "\n")
        return path


def replay_segment(seg: Segment, n: int = None) -> dict:
    """Re-run a recorded segment from its start values and events with the twin, the way the
    RTL replay drives the register bus (events applied at the tick boundary before the tick).
    Returns dict(x_p, u, flags, x_p_end) like twin.run_loop."""
    f, c = seg.fmt, seg.consts
    x_ref, x_p = list(seg.x_ref0), list(seg.x0_p)
    out = {"x_p": [], "u": [], "flags": []}
    for k in range(seg.n_ticks if n is None else n):
        ev = seg.events.get(k, {})
        x_ref = ev.get("x_ref", x_ref)
        if "K" in ev:
            c = dataclasses.replace(c, K=ev["K"])
        x_c = twin.plant_to_ctrl(x_p, f)
        u, fl = twin.ctrl_step(x_c, x_ref, c, f)
        x_next, psat = twin.plant_step(x_p, u, ev.get("dist", [0, 0]), c, f)
        out["x_p"].append(x_p)
        out["u"].append(u)
        out["flags"].append(fl | (twin.FLAG_PLANT_SAT if psat else 0))
        x_p = x_next
    out["x_p_end"] = x_p
    return out


def _q(x: float, q) -> int:
    """Quantize with saturation (kicks and requantized states may hit the format limits)."""
    return quantize(float(x), q)[0]

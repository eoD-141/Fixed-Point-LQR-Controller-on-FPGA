"""Shared cocotb runner helper for all RTL tests (pytest side)."""
import hashlib
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SIM_DIR = Path(__file__).resolve().parent
for _p in (str(ROOT), str(SIM_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _build_dir(toplevel, parameters, includes=()):
    """Build dir for (toplevel, HDL parameters, resolved include list).

    The include list is part of the key so two tests with the same HDL parameters but
    different generated headers never share (and overwrite) a build dir.
    """
    parameters = dict(parameters or {})
    tag = "_".join(f"{k}{v}" for k, v in sorted(parameters.items()))
    inc = "|".join(str(Path(p).resolve()) for p in includes)
    if len(tag) > 60:
        tag = hashlib.sha1(tag.encode()).hexdigest()[:12]
    return SIM_DIR / f"sim_build_{toplevel}_{tag}_i{hashlib.sha1(inc.encode()).hexdigest()[:8]}"


def build_and_test(toplevel, sources, parameters, test_module, includes=None, testcase=None):
    """Build `sources` with HDL parameters and run cocotb `test_module` on `toplevel`.

    sources/includes are repo-relative (or absolute). `includes` entries are searched
    before the default rtl/gen. Each (toplevel, parameters) pair gets its own build dir.
    `testcase` optionally restricts the cocotb tests run (name or list of names).
    The parameters are also exported to the cocotb test as JSON in env LQR_PARAMS.
    Returns the path of the results XML.
    """
    from cocotb_tools.runner import get_runner

    def _abs(p):
        p = Path(p)
        return p if p.is_absolute() else ROOT / p

    parameters = dict(parameters or {})
    inc = [str(_abs(p)) for p in (includes or [])] + [str(ROOT / "rtl" / "gen")]
    build_dir = _build_dir(toplevel, parameters, inc)
    # per-config default.json lives next to the generated header (first include that has one)
    gen_dirs = [d for d in inc if (Path(d) / "default.json").is_file()]

    runner = get_runner(os.getenv("SIM", "icarus"))
    runner.build(
        sources=[str(_abs(s)) for s in sources],
        hdl_toplevel=toplevel,
        parameters=parameters,
        includes=inc,
        build_dir=str(build_dir),
        always=True,
        build_args=["-g2005"],
        timescale=("1ns", "1ps"),
    )
    return runner.test(
        hdl_toplevel=toplevel,
        test_module=test_module,
        testcase=testcase,
        results_xml=str(build_dir / "results.xml"),
        test_dir=str(SIM_DIR),
        build_dir=str(build_dir),
        extra_env={
            "LQR_PARAMS": json.dumps(parameters),
            **({"LQR_GEN_DIR": gen_dirs[0]} if gen_dirs else {}),
            "PYTHONPATH": os.pathsep.join(
                [str(ROOT), str(SIM_DIR)] + ([os.environ["PYTHONPATH"]] if os.environ.get("PYTHONPATH") else [])
            ),
        },
    )


def gen_dir(W, WP=32, mode="nearest", pmode="nearest"):
    """Per-config directory holding the generated lqr_params.vh / default.json (ruling R2).

    Keyed on every generator argument so parallel (xdist) sweeps never collide.
    """
    return SIM_DIR / f"sim_build_lqr_gen_W{W}_WP{WP}_{mode}_{pmode}"


def gen_default_json_dir(W):
    """Where a cocotb test reads default.json: the runner's LQR_GEN_DIR, else gen_dir(W)."""
    env = os.environ.get("LQR_GEN_DIR")
    return Path(env) if env else gen_dir(W)


def gen_params_for(W, WP=32, mode="nearest", pmode="nearest"):
    """Regenerate lqr_params.vh + default.json for the config into gen_dir(...).

    Returns (gdir, Formats). Pass `includes=[gdir]` to build_and_test so the per-config
    header shadows the committed W=18 one in rtl/gen. `pmode` is accepted for the dir key
    but only "nearest" is supported until Formats gains a plant rounding mode (Task 2).
    """
    from model import gen_params
    if pmode != "nearest":
        raise NotImplementedError("pmode != 'nearest' needs Formats.pmode (Plan 4 Task 2)")
    gdir = gen_dir(W, WP, mode, pmode)
    f, _ = gen_params.main(W=W, WP=WP, mode=mode,
                           out_vh=gdir / "lqr_params.vh", out_json=gdir / "default.json")
    return gdir, f

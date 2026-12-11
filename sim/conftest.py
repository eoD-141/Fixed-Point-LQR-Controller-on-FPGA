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
    tag = "_".join(f"{k}{v}" for k, v in sorted(parameters.items()))
    if len(tag) > 60:
        tag = hashlib.sha1(tag.encode()).hexdigest()[:12]
    build_dir = ROOT / "sim" / f"sim_build_{toplevel}_{tag}"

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
            "PYTHONPATH": os.pathsep.join(
                [str(ROOT), str(SIM_DIR)] + ([os.environ["PYTHONPATH"]] if os.environ.get("PYTHONPATH") else [])
            ),
        },
    )


def gen_dir(W):
    """Build directory holding the per-W generated lqr_params.vh / default.json (ruling R2)."""
    return SIM_DIR / f"sim_build_lqr_gen_W{W}"


def gen_params_for(W, WP=32):
    """Regenerate lqr_params.vh + default.json for (W, WP) into gen_dir(W).

    Returns (gdir, Formats). Pass `includes=[gdir]` to build_and_test so the per-W header
    shadows the committed W=18 one in rtl/gen.
    """
    from model import gen_params
    gdir = gen_dir(W)
    f, _ = gen_params.main(W=W, WP=WP, out_vh=gdir / "lqr_params.vh", out_json=gdir / "default.json")
    return gdir, f

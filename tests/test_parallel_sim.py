"""Parallel-safety of the simulation setup (generated headers, build dirs)."""
import json
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT), str(ROOT / "sim")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import conftest as simconf  # noqa: E402  (sim/conftest.py, helpers only)
from model import gen_params, twin, formats  # noqa: E402


def test_gen_dir_keyed_on_config():
    base = simconf.gen_dir(18)
    assert base == simconf.SIM_DIR / "sim_build_lqr_gen_W18_WP32_nearest_nearest"
    assert base != simconf.gen_dir(18, WP=30)
    assert base != simconf.gen_dir(18, mode="trunc")
    assert base != simconf.gen_dir(18, pmode="trunc")
    assert len({simconf.gen_dir(18), simconf.gen_dir(18, WP=30), simconf.gen_dir(18, mode="trunc")}) == 3
    for d in (base, simconf.gen_dir(18, WP=30), simconf.gen_dir(18, mode="trunc")):
        assert d.parent == simconf.SIM_DIR


def test_parallel_gen_no_torn_reads(tmp_path):
    p, q = tmp_path / "lqr_params.vh", tmp_path / "default.json"
    f = formats.choose(12, 32, "nearest")
    Ad, Bd, K = formats.default_model()
    from model import params
    ref = gen_params.render_vh(f, twin.make_consts(f, Ad, Bd, K, params.PARAMS))
    bad, errors = [], []
    start = threading.Barrier(16)

    def writer():
        try:
            start.wait()
            for _ in range(5):
                gen_params.main(W=12, out_vh=p, out_json=q)
        except Exception as e:  # pragma: no cover
            errors.append(e)

    def reader():
        try:
            start.wait()
            for _ in range(200):
                try:
                    text = p.read_text()
                except FileNotFoundError:
                    continue
                except PermissionError:
                    # Windows refuses to open a file while os.replace swaps it; that is a
                    # retryable refusal, not a torn read.
                    if sys.platform != "win32":
                        raise
                    continue
                if text != ref:
                    bad.append(len(text))
        except Exception as e:  # pragma: no cover
            errors.append(e)

    ts = [threading.Thread(target=writer) for _ in range(8)] + \
         [threading.Thread(target=reader) for _ in range(8)]
    for t in ts:
        t.start()
    for t in ts:
        t.join()
    assert not errors, errors
    assert not bad, f"torn reads: {bad[:5]}"
    assert p.read_text() == ref
    assert sorted(x.name for x in tmp_path.iterdir()) == ["default.json", "lqr_params.vh"]


def test_gen_params_for_forwards_pmode():
    gdir, f = simconf.gen_params_for(8, pmode="trunc")
    assert f.pmode == "trunc" and f.mode == "nearest"
    assert "`define LQR_PROUND 0" in (gdir / "lqr_params.vh").read_text()
    assert json.loads((gdir / "default.json").read_text())["formats"]["pmode"] == "trunc"


def test_build_dir_differs_by_includes(tmp_path):
    params = {"W": 18, "N_MAC": 2}
    a = simconf._build_dir("lqr_core", params, [tmp_path / "a"])
    b = simconf._build_dir("lqr_core", params, [tmp_path / "b"])
    assert a != b
    assert a == simconf._build_dir("lqr_core", params, [tmp_path / "a"])
    assert a.parent == simconf.SIM_DIR


def test_build_dir_differs_by_module_and_testcase(tmp_path):
    params, inc = {"W": 18}, [tmp_path]
    base = simconf._build_dir("lqr_system", params, inc, "test_a", ["x"])
    assert base == simconf._build_dir("lqr_system", params, inc, "test_a", ["x"])
    assert base != simconf._build_dir("lqr_system", params, inc, "test_b", ["x"])
    assert base != simconf._build_dir("lqr_system", params, inc, "test_a", ["y"])
    assert base != simconf._build_dir("lqr_system", params, inc, "test_a", None)

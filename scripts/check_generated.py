"""CI check: committed generated parameters match a fresh regeneration.

The Verilog header and every integer constant in the JSON must match exactly.
The JSON's "float" section (reference matrices) is compared with a relative
tolerance, because numpy/scipy versions differ in the last few digits.

Usage: python scripts/check_generated.py   (from the repo root)
"""
import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from model import gen_params  # noqa: E402

RTOL = 1e-9
ATOL = 1e-15


def floats_close(a, b, path="float"):
    if a == b:
        return True
    if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        return all(floats_close(x, y, f"{path}[{i}]") for i, (x, y) in enumerate(zip(a, b)))
    if isinstance(a, dict) and isinstance(b, dict) and a.keys() == b.keys():
        return all(floats_close(a[k], b[k], f"{path}.{k}") for k in a)
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if math.isclose(a, b, rel_tol=RTOL, abs_tol=ATOL):
            return True
    print(f"mismatch at {path}: committed={a!r} regenerated={b!r}")
    return False


def main() -> int:
    with tempfile.TemporaryDirectory() as tmp:
        vh, js = Path(tmp) / "lqr_params.vh", Path(tmp) / "default.json"
        gen_params.main(W=18, out_vh=str(vh), out_json=str(js))
        ok = True
        if vh.read_text() != (ROOT / "rtl/gen/lqr_params.vh").read_text():
            print("rtl/gen/lqr_params.vh differs from a fresh regeneration")
            ok = False
        new = json.loads(js.read_text())
        old = json.loads((ROOT / "sim/vectors/default.json").read_text())
        if {k: v for k, v in old.items() if k != "float"} != {k: v for k, v in new.items() if k != "float"}:
            print("sim/vectors/default.json integer constants or formats differ")
            ok = False
        ok = floats_close(old.get("float"), new.get("float")) and ok
    print("generated files OK" if ok else "generated files are stale: run python -m model.gen_params --W 18")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

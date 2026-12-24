"""The generated inputs of docs/paper/main.tex are current and complete."""
import math
import re

import numpy as np
import pytest

from scripts import paper_assets as P


@pytest.fixture(scope="module")
def data():
    return P.load()


@pytest.mark.parametrize("name", ["numbers", "tables"])
def test_committed_file_is_current(data, name):
    fresh = getattr(P, f"{name}_tex")(data)
    assert (P.PAPER / f"{name}.tex").read_text() == fresh, "run scripts/paper_assets.py"


def test_every_number_is_used_and_every_figure_exists(data):
    tex = (P.PAPER / "main.tex").read_text(encoding="utf-8")
    unused = [k for k in P.numbers(data) if not re.search(rf"\\{k}(?![A-Za-z])", tex)]
    assert not unused
    for fig in re.findall(r"\\includegraphics\[[^]]*\]\{([^}]*)\}", tex):
        assert (P.PAPER / f"{fig}.pdf").exists()


@pytest.mark.parametrize("s", [0.05, 0.12, 0.36, 1.0])
def test_lag1_theory_against_direct_sampling(s):
    rng = np.random.default_rng(1)
    x = rng.uniform(0, 1, 400000)
    y = x + rng.normal(0, s, x.size)
    a, b = np.round(x) - x, np.round(y) - y
    assert np.mean(a * b) * 12 == pytest.approx(P.lag1_theory(s), abs=0.01)


def test_bias_closed_form_matches_matrix_model():
    from model import formats, fxp_effects as E
    for W in (12, 18):
        m = E.noise_prediction(W, "trunc")["mean"][1] * 2.0 ** formats.choose(W).FS
        assert math.isclose(m, P.bias_lsb(W), rel_tol=2e-3)

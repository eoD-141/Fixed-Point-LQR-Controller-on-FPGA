"""K-aware formats: formats.choose(..., K=) follows retuned gains (Plan 2, Task 1)."""
import numpy as np
import pytest

from model import formats, gains, params, twin
from model.formats import Formats, choose

AD, BD, K0 = formats.default_model()


def _consts(f, K):
    return twin.make_consts(f, AD, BD, K, params.PARAMS)


def test_choose_default_unchanged():
    want = Formats(W=18, FS=13, FK=17, FU=16, WP=32, FP=27, FA=30, FB=30)
    assert choose(18) == want
    assert choose(18, K=K0) == want


def test_choose_with_large_K():
    K4 = 4 * K0
    f = choose(18, K=K4)
    assert f.FK == 15
    c = _consts(f, K4)
    assert all(abs(v) <= 2**17 - 1 for row in c.K for v in row)


def test_choose_with_small_K():
    assert choose(18, K=K0 / 8).FK == 20


@pytest.mark.parametrize("W", [8, 12, 18, 24])
@pytest.mark.parametrize("a,b", [(100, 1), (1, 0.01), (0.01, 100)])
def test_retuned_dlqr_gains_fit(W, a, b):
    K = gains.design(AD, BD, params.Q_DEFAULT * a, params.R_DEFAULT * b)
    _consts(choose(W, K=K), K)


def test_range_maxima_cached():
    K = K0 * 1.2345
    m1 = formats.range_maxima(K)
    hits = formats._range_maxima.cache_info().hits
    m2 = formats.range_maxima(np.array(K))
    assert m1 == m2
    assert formats._range_maxima.cache_info().hits == hits + 1
    assert m1["gain"] == pytest.approx(np.abs(K).max())


@pytest.mark.parametrize("K,match", [
    (np.full((2, 6), np.nan), "finite"),
    (K0.T, "2x6"),
    (K0[:1], "2x6"),
    (-K0, "unstable"),
])
def test_infeasible_K_rejected(K, match):
    with pytest.raises(ValueError, match=match):
        choose(18, K=K)


def test_K_diverging_under_clamp():
    K = gains.design(AD, BD, params.Q_DEFAULT * np.diag([100, 100, 1, 1, 1, 1]), params.R_DEFAULT)
    with pytest.raises(ValueError, match="diverges under the thrust clamp"):
        choose(18, K=K)


def test_K_too_large_for_word_length(monkeypatch):
    m = dict(formats.range_maxima(), gain=100.0)          # 2 x 100 needs 9 bits with sign
    monkeypatch.setattr(formats, "range_maxima", lambda K=None: m)
    with pytest.raises(ValueError, match="gain range 100 .* does not fit 8-bit words"):
        choose(8, K=K0)

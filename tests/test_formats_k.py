"""K-aware formats: formats.choose(..., K=) follows retuned gains (Plan 2, Task 1)."""
import time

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
    t0 = time.perf_counter()
    m1 = formats.range_maxima(K)
    t1 = time.perf_counter()
    m2 = formats.range_maxima(np.array(K))
    t2 = time.perf_counter()
    assert m1 == m2
    assert (t2 - t1) * 10 < (t1 - t0)
    assert m1["gain"] == pytest.approx(np.abs(K).max())

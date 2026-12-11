from model.fixed import QFormat, quantize, round_shift, saturate, to_unsigned, from_unsigned


def test_qformat_limits():
    q = QFormat(18, 14)
    assert q.min_int == -131072
    assert q.max_int == 131071
    assert q.lsb == 2**-14


def test_round_negative_half():
    assert round_shift(-3, 1) == -1
    assert round_shift(-1, 1) == 0
    assert round_shift(3, 1) == 2
    assert round_shift(-3, 1, "trunc") == -2


def test_saturate():
    assert saturate(131072, 18) == (131071, True)
    assert saturate(-131073, 18) == (-131072, True)
    assert saturate(5, 18) == (5, False)


def test_quantize():
    assert quantize(1.0, QFormat(18, 14)) == (16384, False)
    assert quantize(100.0, QFormat(18, 14))[1] is True


def test_unsigned_roundtrip():
    for v in [-131072, -1, 0, 131071]:
        assert from_unsigned(to_unsigned(v, 18), 18) == v

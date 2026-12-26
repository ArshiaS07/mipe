import numpy as np
import pytest

from mipe.clocks import least_squares, line_under

SENT = np.arange(0, 600, 0.0125)
LATE = np.random.default_rng(1).exponential(0.5e-3, len(SENT))


@pytest.mark.parametrize("drift", [-60e-6, 0.0, 60e-6])
def test_the_line_lies_under_all_messages_and_touches_the_earliest(drift: float) -> None:
    received = SENT + 0.004 + drift * SENT + LATE
    offset, found = line_under(SENT, received)
    left = received - (SENT + offset + found * SENT)
    assert left.min() == pytest.approx(0, abs=1e-12)
    assert np.count_nonzero(left < 1e-12) == 2
    assert offset == pytest.approx(0.004, abs=5e-6)
    assert found == pytest.approx(drift, abs=2e-8)


def test_a_pause_of_the_pc_does_not_move_the_line() -> None:
    received = SENT + LATE
    received[30_000:30_400] = received[30_400]  # 5 s in which nobody read
    offset, drift = line_under(SENT, received)
    assert offset + 300 * drift == pytest.approx(0, abs=5e-6)


def test_the_line_is_the_highest_in_the_middle() -> None:
    late = np.full(len(SENT), 1e-3)
    late[[0, 20_000, -1]] = [0.4e-3, 0.0, 0.2e-3]  # a clock that bends has more than one edge
    offset, drift = line_under(SENT, SENT + late)
    assert drift == pytest.approx(0.2e-3 / (SENT[-1] - SENT[20_000]), abs=1e-12)
    assert offset == pytest.approx(-drift * SENT[20_000], abs=1e-12)


def test_least_squares_is_late_by_the_mean() -> None:
    offset, drift = least_squares(SENT, SENT + 0.004 + 20e-6 * SENT + LATE)
    assert offset == pytest.approx(0.0045, abs=2e-5)
    assert drift == pytest.approx(20e-6, abs=5e-8)

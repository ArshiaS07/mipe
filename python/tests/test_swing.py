import numpy as np
import pytest

from mipe.swing import find_delay, find_swings

TIME = np.arange(0, 20, 0.0085)


def swing(time: np.ndarray, start: float, seconds: float, turns: float) -> np.ndarray:
    """An angle [rad] that goes to and fro `turns` times, and rests before and after."""
    inside = np.clip((time - start) / seconds, 0, 1)
    return 0.03 * np.sin(2 * np.pi * turns * inside)


def test_a_swing_is_found_with_its_joint_and_its_times() -> None:
    joints = np.zeros((len(TIME), 6))
    joints[:, 3] = swing(TIME, 5, 8, 4)
    [(joint, start, end)] = find_swings(TIME, joints)
    assert joint == 3
    assert start == pytest.approx(5, abs=0.11)
    assert end == pytest.approx(13, abs=0.11)


def test_two_swings_are_two() -> None:
    joints = np.zeros((len(TIME), 6))
    joints[:, 0] = swing(TIME, 0.5, 5, 3) + swing(TIME, 7, 5, 3)
    joints[:, 2] = swing(TIME, 14, 5, 3)
    assert [joint for joint, _, _ in find_swings(TIME, joints)] == [0, 0, 2]


def test_three_turning_points_are_enough() -> None:
    joints = np.zeros((len(TIME), 6))
    joints[:, 0] = swing(TIME, 5, 8, 1.5)
    assert len(list(find_swings(TIME, joints))) == 1


@pytest.mark.parametrize("turns", [0.25, 1.0])
def test_a_joint_that_seldom_turns_round_does_not_swing(turns: float) -> None:
    joints = np.zeros((len(TIME), 6))
    joints[:, 0] = swing(TIME, 5, 8, turns)
    assert list(find_swings(TIME, joints)) == []


def test_two_joints_together_are_no_swing() -> None:
    joints = np.zeros((len(TIME), 6))
    joints[:, 0] = joints[:, 1] = swing(TIME, 5, 8, 4)
    assert list(find_swings(TIME, joints)) == []


def test_an_arm_at_rest_has_no_swing() -> None:
    assert list(find_swings(TIME, np.zeros((len(TIME), 6)))) == []


@pytest.mark.parametrize("late", [-0.0242, 0.0, 0.0136, 0.07])
def test_the_delay_is_found_without_knowing_the_function(late: float) -> None:
    angle = swing(TIME, 5, 8, 4)
    time = np.arange(5.1, 12.9, 0.025)
    then = np.interp(time - late, TIME, angle)
    values = np.column_stack([np.cos(40 * then), 1 / (1 + (30 * then) ** 2)])
    values += np.random.default_rng(3).normal(0, 0.001, values.shape)
    assert find_delay(TIME, angle, [(time, values)]) == pytest.approx(late, abs=0.15e-3)


def test_a_sensor_that_sees_nothing_does_no_harm() -> None:
    angle = swing(TIME, 5, 8, 4)
    time = np.arange(5.1, 12.9, 0.025)
    sees = np.cos(40 * np.interp(time - 0.0136, TIME, angle))[:, None]
    nothing = np.random.default_rng(3).normal(0, 0.001, (len(time), 1))
    sensors = [(time, nothing), (time, sees), (time, nothing)]
    assert find_delay(TIME, angle, sensors) == pytest.approx(0.0136, abs=0.15e-3)


def test_a_gyroscope_may_have_an_offset() -> None:
    angle = swing(TIME, 5, 8, 4)
    time = np.arange(5.1, 12.9, 0.0025)
    turned = np.interp(time - 0.02, TIME, angle) + 0.008 * time
    assert find_delay(TIME, angle, [(time, turned[:, None])]) == pytest.approx(0.02, abs=1e-5)

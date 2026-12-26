"""How late a device is, found from a swing.

While one joint alone swings to and fro, whatever a device measures belongs to the angle of that
joint: the same angle gives the same value, on the way there and on the way back. If the device is
late the two ways differ, and its delay is the shift in time that lays them onto each other. This
needs no model of the magnet and no calibration.
"""

from collections.abc import Iterator, Sequence

import numpy as np
from numpy.polynomial.chebyshev import chebvander
from numpy.typing import NDArray
from scipy.optimize import minimize_scalar

type Floats = NDArray[np.float64]

LIMIT = 0.1  # s, no device is further off than that
STEP = 0.2  # s, a joint moves if it is somewhere else after this time
MOVES = np.radians(0.01)  # a joint at rest does not change at all: the robot reports its command
PAUSE = 0.5  # s, a joint may stand still for so long where it turns round
TURNS = 3  # a swing turns round at least so often
DEGREE = 8  # of the smooth function of the angle


def find_swings(time: Floats, joints: Floats) -> Iterator[tuple[int, float, float]]:
    """Where one joint alone swings: its column, and the start and the end [s]."""
    step = round(STEP / float(np.median(np.diff(time))))
    way = joints[step:] - joints[:-step]
    middle = time[step // 2 : step // 2 + len(way)]
    moves = np.abs(way) > MOVES
    rows = np.flatnonzero(moves.any(axis=1))
    alone = np.where(moves[rows].sum(axis=1) == 1, moves[rows].argmax(axis=1), -1)
    breaks = (np.diff(alone) != 0) | (np.diff(middle[rows]) > PAUSE)
    for stretch in np.split(np.arange(len(rows)), np.flatnonzero(breaks) + 1):
        if len(stretch) == 0 or alone[stretch[0]] < 0:
            continue
        joint, inside = int(alone[stretch[0]]), rows[stretch]
        if np.count_nonzero(np.diff(np.sign(way[inside, joint]))) >= TURNS:
            yield joint, float(middle[inside[0]]), float(middle[inside[-1]])


def find_delay(
    angle_time: Floats, angle: Floats, sensors: Sequence[tuple[Floats, Floats]]
) -> float:
    """The shift [s] with which everything measured is a smooth function of the angle.

    A sensor is its times [s] and its values, a row for each time. Smooth is a polynomial. Beside it
    stands a straight line in time, which is what the offset of a gyroscope adds to an angle.
    """

    def left_over(shift: float) -> float:
        total = 0.0
        for time, values in sensors:
            at = np.interp(time - shift, angle_time, angle)
            smooth = chebvander(2 * (at - angle.min()) / np.ptp(angle) - 1, DEGREE)
            terms = np.column_stack([smooth, np.linspace(-1, 1, len(time))])
            total += float(np.square(values - terms @ np.linalg.lstsq(terms, values)[0]).sum())
        return total

    shifts, distance = np.linspace(-LIMIT, LIMIT, 21, retstep=True)
    near = shifts[np.argmin([left_over(shift) for shift in shifts])]
    bounds = (near - distance, near + distance)
    return float(minimize_scalar(left_over, bounds=bounds, options={"xatol": 1e-6}).x)

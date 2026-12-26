"""The clock of a device, found from the messages of one recording.

Every message has two times: `sent`, by the clock of the device, and `received`, by that of the PC.
Here both are in s since the first message. A clock is a line with an offset [s] and a drift:

    time on the clock of the PC = sent + offset + drift * sent
"""

from collections.abc import Callable

import numpy as np
from numpy.typing import NDArray
from scipy.spatial import ConvexHull

type Floats = NDArray[np.float64]


def line_under(sent: Floats, received: Floats) -> tuple[float, float]:
    """The highest line that lies under all messages, an edge of their lower convex hull.

    A message can be late, but never early. So none lies under the clock, and those that were the
    least late lie on it (Zhang, Liu, Xia, Clock synchronization algorithms for network
    measurements, INFOCOM 2002). Highest means: in the middle of the recording.
    """
    late = received - sent
    corners = ConvexHull(np.column_stack([sent, late])).vertices  # counterclockwise
    corners = np.roll(corners, -np.argmin(sent[corners]))
    lower = corners[: np.argmax(sent[corners]) + 1]  # along the underside, from left to right
    right = np.searchsorted(sent[lower], (sent[0] + sent[-1]) / 2)
    a, b = lower[right - 1], lower[right]
    drift = (late[b] - late[a]) / (sent[b] - sent[a])
    return float(late[a] - drift * sent[a]), float(drift)


def least_squares(sent: Floats, received: Floats) -> tuple[float, float]:
    """The line through the middle of all messages, later than the clock by their mean delay."""
    drift, offset = np.polyfit(sent, received - sent, 1)
    return float(offset), float(drift)


CLOCKS: dict[str, Callable[[Floats, Floats], tuple[float, float]]] = {
    "line": line_under,
    "least-squares": least_squares,
}

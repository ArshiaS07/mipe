"""The path that the arm is to drive, and when it did.

A path is a text with a line for each waypoint of the flange: time [s], x y z [m], qx qy qz qw.
Lines that begin with # are comments. Two of them mean something here:

    # section NAME      from the next waypoint on this section is driven
    # section           from the next waypoint on none is
"""

from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

import numpy as np
from numpy.typing import NDArray
from scipy.optimize import minimize_scalar

type Floats = NDArray[np.float64]

SLACK = 1.0  # s, a recording may begin so much after the path, or end so much before it
GRID = 0.1  # s, between the first guesses for the beginning
GUESSED_WITH = 3000  # rows, enough for a guess
WAYPOINT = "%.6f" + 7 * " %.7f"  # a microsecond, and a tenth of a micrometre


@dataclass(frozen=True)
class Section:
    name: str
    start: float  # s, since the beginning of the path
    end: float


@dataclass(frozen=True)
class Plan:
    time: Floats  # s, since the beginning
    position: Floats  # m, of the flange, a row for each time
    sections: list[Section]


def read_path(file: Path) -> Plan:
    rows: list[list[float]] = []
    marks: list[tuple[int, str]] = []  # the next waypoint, and the name
    for line in file.read_text().splitlines():
        words = line.split()
        if words[:2] == ["#", "section"]:
            marks.append((len(rows), " ".join(words[2:])))
        elif words and not words[0].startswith("#"):
            rows.append([float(word) for word in words])
    path = np.array(rows)
    times = np.append(path[:, 0], path[-1, 0])  # a mark may stand after the last waypoint
    marks.append((len(rows), ""))
    sections = [
        Section(name, float(times[row]), float(times[end]))
        for (row, name), (end, _) in pairwise(marks)
        if name
    ]
    return Plan(path[:, 0], path[:, 1:4], sections)


def write_path(file: Path, pieces: Sequence[tuple[str, Floats]], made: str) -> None:
    """A piece is a section, or without a name none. It begins with the last row of the one before.

    A row has the eight numbers of a waypoint. `made` says by what, and from what.
    """
    with file.open("w") as lines:
        lines.write(f"# {made}\n# time x y z qx qy qz qw\n")
        for name, rows in pieces:
            lines.write(f"# section {name}".rstrip() + "\n")
            np.savetxt(lines, rows[:-1], fmt=WAYPOINT)
        np.savetxt(lines, pieces[-1][1][-1:], fmt=WAYPOINT)


def beside(plan: Plan, beginning: float, time: Floats, position: Floats) -> Floats:
    """How far the arm was from the path [m], at each time while the path lasted."""
    during = (time >= beginning) & (time <= beginning + plan.time[-1])
    planned = np.column_stack(
        [np.interp(time[during] - beginning, plan.time, axis) for axis in plan.position.T]
    )
    return np.asarray(np.linalg.norm(position[during] - planned, axis=1))


def find_beginning(plan: Plan, time: Floats, position: Floats) -> float:
    """When the arm was at the first waypoint [s], from the places that the robot reported.

    The time of the call that starts a path does not tell: the controller first reads all points,
    which takes 1.7 s for 30 000 of them.
    """

    def distance(beginning: float, every: int = 1) -> float:
        return float(np.square(beside(plan, beginning, time[::every], position[::every])).mean())

    last = time[-1] - plan.time[-1]
    if last < time[0] - SLACK:
        raise ValueError("the path takes longer than the recording")
    guesses = np.arange(time[0] - SLACK, last + SLACK, GRID)
    every = max(1, len(time) // GUESSED_WITH)
    near = guesses[np.argmin([distance(guess, every) for guess in guesses])]
    bounds = (near - GRID, near + GRID)
    return float(minimize_scalar(distance, bounds=bounds, options={"xatol": 1e-5}).x)

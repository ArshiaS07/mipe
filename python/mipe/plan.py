"""Draws the path of a run from two short texts, which docs/run.md describes.

The text of the run is a list of sections. Each is a shape, one of the functions below that are
called swing, rest, weave and tumble. What the text can say about a shape are its arguments.

A path is drawn for the magnet, and begins and ends at the origin. Every shape begins and ends at
rest, with the tool hanging straight down over the origin. So the ways from one section to the next
are vertical.
"""

import argparse
from collections.abc import Callable, Sequence
from dataclasses import dataclass, replace
from importlib.metadata import version
from inspect import signature
from itertools import product
from math import ceil, lcm
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import ArrayLike, NDArray
from scipy.spatial.transform import Rotation

from mipe.path import write_path

type Floats = NDArray[np.float64]
type Curve = Callable[[Floats], tuple[Floats, Rotation]]  # numbers to places [m] and attitudes

# The texts have mm and degrees, as the pendant of the robot has. Everything here is in m and rad.
MM, DEGREE = 1e-3, np.pi / 180
LENGTHS = ("origin", "lowest", "magnet", "from", "to", "height", "size", "speed")
ANGLES = ("turn", "turns", "lean", "leans", "angle", "turning")
UNITS = dict.fromkeys(LENGTHS, MM) | dict.fromkeys(ANGLES, DEGREE)

X, Y, UP = np.eye(3)
STEP = 0.02  # s, between two waypoints. With 0.05 the wrist would have to turn too suddenly
RAMP = 1.0  # s, from rest to full speed, and as long to a stop
PAUSE = 0.5  # s, before each section, for the arm to come to rest
FINE = 20001  # points, to measure how long a curve is
ABOVE = 100 * MM  # so high over the origin begins the way down to it
WAY = (40 * MM, 20 * DEGREE)  # speed and turning per second, between two sections
ROUNDING = 1e-3 * MM
LEANS = np.array([0, 40, 80, 110]) * DEGREE
TURNS = np.array([-150, -90, -30, 30, 90, 150]) * DEGREE


@dataclass(frozen=True)
class Lab:
    """Where the path is, as seen from the base of the robot, and with what it is driven."""

    origin: Floats  # m, the flange where the path begins and ends. The tool never comes lower
    lowest: float  # m, the lowest that the origin may be
    turn: float  # rad, of the flange about the vertical, while the tool hangs straight down
    magnet: Floats  # m, as seen from the flange
    corners: Floats  # m, of a box around the tool, as seen from the flange, a row for each

    @property
    def hanging(self) -> Rotation:
        return Rotation.from_euler("ZX", [self.turn, np.pi])

    @property
    def centre(self) -> Floats:
        """The magnet while the flange is at the origin [m]."""
        return np.asarray(self.origin + self.hanging.apply(self.magnet))


@dataclass(frozen=True)
class Motion:
    """Of the tool, as seen from the base of the robot."""

    time: Floats  # s, since the beginning of the motion
    magnet: Floats  # m, a row for each time
    tool: Rotation  # from the flange to the base


def about(axis: Floats, angles: ArrayLike) -> Rotation:
    return Rotation.from_rotvec(np.multiply.outer(angles, axis))


def flange(motion: Motion, lab: Lab) -> Floats:
    """Where the flange is [m], a row for each time."""
    return np.asarray(motion.magnet - motion.tool.apply(lab.magnet))


def bottom(tool: Rotation, lab: Lab) -> Floats:
    """How high over the flange the lowest corner of the tool is [m], so mostly less than 0."""
    return np.asarray(np.min(tool.as_matrix()[..., 2, :] @ lab.corners.T, axis=-1))


def lowest(motion: Motion, lab: Lab) -> float:
    """The height of the flange [m] at which the hanging tool is as low as this motion ever is."""
    corner = flange(motion, lab)[:, 2] + bottom(motion.tool, lab)
    return float(np.min(corner) - bottom(lab.hanging, lab))


def soft(time: Floats) -> Floats:
    """How far one gets while the speed grows from 0 to 1 in the first second, and stays."""
    growing = np.clip(time, 0, 1)
    return growing / 2 - np.sin(np.pi * growing) / (2 * np.pi) + np.maximum(time - 1, 0)


def drive(curve: Curve, first: float, last: float, speed: float, turning: float) -> Motion:
    """Along a curve at an even pace, from one of its numbers to another, with soft ends.

    The magnet never moves faster than `speed` [m/s] and the tool never turns faster than
    `turning` [rad/s]. Where it does both, each is slower.
    """
    numbers = np.linspace(first, last, FINE)
    magnet, tool = curve(numbers)
    moved = np.linalg.norm(np.diff(magnet, axis=0), axis=1)
    turned = (tool[:-1].inv() * tool[1:]).magnitude()
    needed = np.append(0, np.cumsum(np.hypot(moved / speed, turned / turning)))  # s, at full pace
    lasts = max(needed[-1], RAMP) + RAMP
    pace = needed[-1] / (lasts - RAMP)  # 1, or less on a curve too short for full pace
    steps = ceil(round(lasts / STEP, 6))
    time = np.linspace(0, lasts, steps + 1)
    done = pace * RAMP * (soft(time / RAMP) - soft((time - lasts) / RAMP + 1))
    return Motion(STEP * np.arange(steps + 1.0), *curve(np.interp(done, needed, numbers)))


def still(magnet: Floats, tool: Rotation, seconds: float) -> Motion:
    twice = Rotation.concatenate([tool, tool])
    return Motion(np.array([0, seconds]), np.stack([magnet, magnet]), twice)


def join(motions: Sequence[Motion]) -> Motion:
    """One after the other. Each begins where the one before it ends."""
    starts = np.cumsum([0, *(motion.time[-1] for motion in motions[:-1])])
    times = [start + motion.time for start, motion in zip(starts, motions, strict=True)]
    return Motion(
        np.concatenate([times[0], *(time[1:] for time in times[1:])]),
        np.concatenate([motions[0].magnet, *(motion.magnet[1:] for motion in motions[1:])]),
        Rotation.concatenate([motions[0].tool, *(motion.tool[1:] for motion in motions[1:])]),
    )


def swing(
    lab: Lab,
    *,
    height: float = 15 * MM,
    angle: float = 5 * DEGREE,
    period: float = 3.0,
    times: int = 4,
) -> Motion:
    """Joint 1 alone goes to and fro. It shows how late each device is."""
    time = STEP * np.arange(round(times * period / STEP) + 1.0)
    grown = np.clip(np.minimum(time, time[-1] - time) / (period / 4), 0, 1)
    wide = angle * (1 - np.cos(np.pi * grown)) / 2  # a straight ramp would end with a knock
    turned = about(UP, wide * np.sin(2 * np.pi * time / period))
    return Motion(time, turned.apply(lab.centre + height * UP), turned * lab.hanging)


def rest(lab: Lab, *, seconds: float, height: float = 15 * MM) -> Motion:
    """Nothing moves. It shows how much each sensor scatters."""
    return still(lab.centre + height * UP, lab.hanging, seconds)


def weave(
    lab: Lab,
    *,
    height: Sequence[float],
    size: Sequence[float] = (160 * MM, 140 * MM),
    lean: float = 20 * DEGREE,
    turn: float = 90 * DEGREE,
    loops: Sequence[int] = (7, 6, 4),
    speed: float = 40 * MM,
    turning: float = 20 * DEGREE,
) -> Motion:
    """To and fro in x, y and height, each in loops of its own, while the tool leans and turns.

    A leaning tool is lifted, so that no corner of it comes lower than that of a hanging one.
    """
    low, high = height

    def under(tool: Rotation) -> Floats:  # so far under the magnet is the lowest corner
        return np.asarray(tool.apply(lab.magnet)[..., 2] - bottom(tool, lab))

    def curve(u: Floats) -> tuple[Floats, Rotation]:
        a = 2 * np.pi * u
        leaning = about(X, lean * np.sin(7 * a)) * about(Y, lean * np.sin(11 * a))
        tool = about(UP, turn * np.sin(2 * a)) * leaning * lab.hanging
        x, y = (side / 2 * np.sin(n * a) for side, n in zip(size, loops[:2], strict=True))
        z = (low + high) / 2 - (high - low) / 2 * np.cos(loops[2] * a)
        z += under(tool) - under(lab.hanging)
        return lab.centre + np.column_stack([x, y, z]), tool

    return drive(curve, 0, 1, speed, turning)


def tumble(
    lab: Lab,
    *,
    height: float = 100 * MM,
    leans: Floats = LEANS,
    turns: Floats = TURNS,
    seconds: float = 3.0,
    speed: float = 400 * MM,
    turning: float = 60 * DEGREE,
) -> Motion:
    """The tool rests in many attitudes, so gravity pulls at the IMU from all sides.

    The flange stays in its place. The tool leans away from the robot, by each angle with each turn.
    """
    fixed = lab.origin + height * UP
    away = lab.origin * [1, 1, 0] / np.linalg.norm(lab.origin[:2])
    # Lean and turn both change every time, because a turn about a new axis shows the axes of a
    # gyroscope best. The number of rounds shifts them against each other, so no pair comes twice.
    n, m = len(leans), len(turns)
    stops = [(leans[k % n], turns[(k + k // lcm(n, m)) % m]) for k in range(n * m)]
    leaning, turned = np.array([(0, 0), *stops, (0, 0)]).T
    numbers = np.arange(len(leaning))

    def curve(at: Floats) -> tuple[Floats, Rotation]:
        leans_now = about(np.cross(away, UP), np.interp(at, numbers, leaning))
        tool = leans_now * about(UP, np.interp(at, numbers, turned)) * lab.hanging
        return fixed + tool.apply(lab.magnet), tool

    motions = []
    for stop in numbers[:-1]:
        way = drive(curve, stop, stop + 1, speed, turning)
        motions += [way, still(way.magnet[-1], way.tool[-1], seconds)]
    return join(motions)


SHAPES: dict[str, Callable[..., Motion]] = {
    shape.__name__: shape for shape in (swing, rest, weave, tumble)
}


def in_si(numbers: dict[str, Any]) -> dict[str, Any]:
    return {key: np.multiply(n, UNITS[key]) if key in UNITS else n for key, n in numbers.items()}


def read_lab(file: Path) -> Lab:
    text = yaml.safe_load(file.read_text())
    try:
        numbers = in_si({key: text[key] for key in ("origin", "lowest", "turn", "magnet")})
        box = in_si({key: text["tool"][key] for key in ("from", "to")})
    except KeyError as error:
        raise SystemExit(f"{file} does not say {error}") from error
    return Lab(**numbers, corners=np.array(list(product(*zip(*box.values(), strict=True)))))


def draw_section(lab: Lab, shape: str = "", name: str = "", **numbers: Any) -> tuple[str, Motion]:
    if shape not in SHAPES:
        raise SystemExit(f"there is no shape '{shape}', only {', '.join(SHAPES)}")
    try:
        signature(SHAPES[shape]).bind(lab, **numbers)
    except TypeError as error:
        raise SystemExit(f"{name or shape}: {error}") from error
    return name or shape, SHAPES[shape](lab, **in_si(numbers))


def way(lab: Lab, start: Floats, end: Floats) -> Motion:
    """Straight from one place of the magnet to another, and a pause."""

    def curve(u: Floats) -> tuple[Floats, Rotation]:
        return start + np.multiply.outer(u, end - start), about(UP, 0 * u) * lab.hanging

    return join([drive(curve, 0, 1, *WAY), still(end, lab.hanging, PAUSE)])


def draw_down(lab: Lab) -> list[tuple[str, Motion]]:
    """From over the origin straight down to it."""
    return [("", way(lab, lab.centre + ABOVE * UP, lab.centre))]


def draw(run: Path, lab: Lab) -> list[tuple[str, Motion]]:
    """The sections by name, and the ways before, between and after them, which have none."""
    here = lab.centre
    pieces = []
    for section in yaml.safe_load(run.read_text())["sections"]:
        name, motion = draw_section(lab, **section)
        pieces += [("", way(lab, here, motion.magnet[0])), (name, motion)]
        here = motion.magnet[-1]
    pieces.append(("", way(lab, here, lab.centre)))

    low = min(lowest(motion, lab) for _, motion in pieces)
    if low < lab.lowest - ROUNDING:
        raise SystemExit(
            f"the tool would come as low as with the flange at {low / MM:.0f} mm, but the lab "
            f"allows {lab.lowest / MM:.0f} mm at the lowest. Nothing is written"
        )
    return pieces


def at_speed(pieces: Sequence[tuple[str, Motion]], speed: float) -> list[tuple[str, Motion]]:
    """The same path in another time. Everything takes longer at a `speed` below 1, rests too."""
    return [(name, replace(motion, time=motion.time / speed)) for name, motion in pieces]


def write(file: Path, pieces: Sequence[tuple[str, Motion]], lab: Lab, source: Path) -> None:
    rows, start = [], 0.0
    for name, motion in pieces:
        columns = (start + motion.time, flange(motion, lab), motion.tool.as_quat())
        rows.append((name, np.column_stack(columns)))
        start += motion.time[-1]
    write_path(file, rows, f"mipe {version('mipe')} from {source}")


def describe(pieces: Sequence[tuple[str, Motion]]) -> str:
    """When each section is, how fast the magnet gets, and how much room it needs."""
    lines, start = [], 0.0
    for name, motion in pieces:
        until = start + motion.time[-1]
        if name:
            speed = np.linalg.norm(np.diff(motion.magnet, axis=0), axis=1) / np.diff(motion.time)
            fastest = np.max(speed) / MM
            lines.append(f"{name:9s} {start:6.1f} to {until:6.1f} s, up to {fastest:3.0f} mm/s")
        start = until
    places = np.concatenate([motion.magnet for _, motion in pieces]) / MM
    box = zip("xyz", places.min(axis=0), places.max(axis=0), strict=True)
    room = ", ".join(f"{axis} {a:.0f} to {b:.0f}" for axis, a, b in box)
    return "\n".join([*lines, f"{start / 60:.1f} minutes, the magnet is in {room} mm"])


def percent(text: str) -> float:
    number = float(text)
    if not number > 0:
        raise argparse.ArgumentTypeError("it must be above 0")
    return number / 100


def add_speed(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--speed",
        type=percent,
        default=1.0,
        metavar="PERCENT",
        help="50 draws the same path for twice the time (100)",
    )


def parse(arguments: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="mipe-plan", description=(__doc__ or "").partition("\n")[0]
    )
    parser.add_argument("run", type=Path, metavar="RUN.yaml", help="the sections of the path")
    parser.add_argument("--lab", type=Path, required=True, metavar="LAB.yaml", help="where it is")
    parser.add_argument("--output", type=Path, required=True, metavar="PATH.txt")
    add_speed(parser)
    return parser.parse_args(arguments)


def main(arguments: Sequence[str] | None = None) -> None:
    options = parse(arguments)
    lab = read_lab(options.lab)
    pieces = at_speed(draw(options.run, lab), options.speed)
    write(options.output, pieces, lab, options.run)
    print(f"{describe(pieces)}\n-> {options.output}")

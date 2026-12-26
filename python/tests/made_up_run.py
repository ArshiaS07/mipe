"""A run that never happened, as the tables that the decoders would write: here the truth is known.

The arm rests, swings joint 1 to and fro, rests, and then drives a loop with two joints. Every
device has a clock of its own, its messages are late by chance, and what it tells is late or early.
"""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

START = 5_000_000_000_000  # ns, on the clock of the PC, when the path begins
BEFORE = 2.5  # s, for which the devices are recorded before the path begins, and after its end
PATH_TIME = 40.0
MAGNETOMETERS_LATE = 0.0136  # s
ROBOT_EARLY = 0.0242
RADIUS = 0.47  # m, of the flange about joint 1


def joints(time: NDArray[np.float64]) -> NDArray[np.float64]:
    """Where the joints really are, at times since the beginning of the path [s]."""
    angles = np.zeros((len(time), 6))
    swing = np.clip(time - 3, 0, 8)  # four times to and fro in 8 s
    angles[:, 0] = 0.03 * np.sin(2 * np.pi * swing / 2) * np.sin(np.pi * swing / 8)
    loop = np.clip(time - 15, 0, 20)
    angles[:, 0] += 0.2 * np.sin(2 * np.pi * loop / 20) ** 3
    angles[:, 1] = 0.1 * np.sin(4 * np.pi * loop / 20) ** 3
    return angles


def position(angles: NDArray[np.float64]) -> NDArray[np.float64]:
    a, b = angles[:, 0], angles[:, 1]
    return np.column_stack([RADIUS * np.cos(a), RADIUS * np.sin(a), 0.4 + 0.3 * b])


def field_at(angles: NDArray[np.float64], sensor: int) -> NDArray[np.float64]:
    """Some smooth function of the place, and an offset [T]. Sensor 0 is too far away."""
    x = 20 * angles[:, 0] + 0.3 * sensor
    y = 10 * angles[:, 1]
    strength = 1e-4 if sensor else 1e-8
    return strength * np.column_stack([np.cos(x) + y, np.sin(1.5 * x) - y, 1 / (1 + x**2) + 1])


@dataclass
class Clock:
    zero: int  # ns, what the device calls the beginning
    drift: float  # it runs slower than the PC by this
    noise: float = 0.5e-3  # s, by which a message is late on average

    def stamps(
        self, time: NDArray[np.float64], rng: np.random.Generator
    ) -> tuple[NDArray[np.int64], NDArray[np.int64]]:
        """Sent and received [ns], for messages that leave at these times."""
        sent = self.zero + np.rint(1e9 * (time + BEFORE) / (1 + self.drift)).astype("i8")
        late = rng.exponential(self.noise, len(time))
        received = np.maximum.accumulate(START + np.rint(1e9 * (time + late)).astype("i8"))
        return sent, received


@dataclass
class MadeUpRun:
    """The three tables and the path. What is true stands beside them."""

    folder: Path
    swings: bool = True
    silent: tuple[float, float] = (0.0, 0.0)  # when the capsule says nothing
    sensors: tuple[int, ...] = (0, 7, 24)
    clocks: dict[str, Clock] = field(
        default_factory=lambda: {
            "imu": Clock(151_000_000_000, -33.8e-6),
            "magnetometers": Clock(9_899_000_000_000, 9e-6),
            "robot": Clock(1_796_683_062_000_000_000, 54.3e-6),
        }
    )

    def __post_init__(self) -> None:
        rng = np.random.default_rng(7)
        self.write_imu(rng)
        self.write_magnetometers(rng)
        self.write_robot(rng)
        self.write_path()

    def joints(self, time: NDArray[np.float64]) -> NDArray[np.float64]:
        return joints(np.maximum(time, 0 if self.swings else 12))

    def write_imu(self, rng: np.random.Generator) -> None:
        ends = np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0025)
        ends = ends[(ends < self.silent[0]) | (ends > self.silent[1])]
        sent, received = self.clocks["imu"].stamps(ends, rng)
        turn = self.joints(ends)[:, 0] - self.joints(ends - 0.0025)[:, 0] + 1e-6  # an offset
        rows = zip(sent.tolist(), received.tolist(), turn.tolist(), strict=True)
        with (self.folder / "capsule.csv").open("w") as out:
            out.write("sent [ns],received [ns],duration [ns],angle_x [rad],angle_y [rad],")
            out.write("angle_z [rad],velocity_x [m/s],velocity_y [m/s],velocity_z [m/s],")
            out.write("clipped,temperature [K]\n")
            last = 0
            for s, r, a in rows:
                duration = s - last if 0 < s - last < 3_000_000 else 2_500_000
                out.write(f"{s},{r},{duration},0,{a:.9g},0,0.001,0.002,0.0245,0,298.26\n")
                last = s

    def write_magnetometers(self, rng: np.random.Generator) -> None:
        time = np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0125)
        sent, received = self.clocks["magnetometers"].stamps(time, rng)
        angles = self.joints(time - MAGNETOMETERS_LATE)
        fields = [
            field_at(angles, sensor) + rng.normal(0, 0.45e-6, (len(time), 3))
            for sensor in self.sensors
        ]
        with (self.folder / "board.csv").open("w") as out:
            out.write("sent [ns],received [ns],sensor,")
            out.write("field_x [T],field_y [T],field_z [T],clipped\n")
            for row, (s, r) in enumerate(zip(sent.tolist(), received.tolist(), strict=True)):
                for sensor, values in zip(self.sensors, fields, strict=True):
                    x, y, z = values[row]
                    # Beyond the range a number means nothing, not even its sign.
                    clipped = row % 50 == sensor
                    out.write(f"{s},{r},{sensor},{-4e-4 if clipped else x:.7g},")
                    out.write(f"{y:.7g},{z:.7g},{int(clipped)}\n")

    def write_robot(self, rng: np.random.Generator) -> None:
        time = np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0085)
        sent, received = self.clocks["robot"].stamps(time, rng)
        angles = self.joints(time + ROBOT_EARLY)
        with (self.folder / "robot.csv").open("w") as out:
            out.write("sent [ns],received [ns],")
            out.write("".join(f"joint_{i} [rad]," for i in range(1, 7)))
            out.write("position_x [m],position_y [m],position_z [m],")
            out.write("rotation_x,rotation_y,rotation_z,rotation_w\n")
            columns = zip(sent, received, angles, position(angles), strict=True)
            for s, r, joint, place in columns:
                values = ",".join(f"{value:.9f}" for value in [*joint, *place, 0, 0.6, 0, 0.8])
                out.write(f"{s},{r},{values}\n")

    def write_path(self) -> None:
        time = np.arange(0, PATH_TIME + 0.01, 0.02)
        with (self.folder / "path.txt").open("w") as out:
            out.write("# # a run for the tests\n# sections: 3\n# time x y z qx qy qz qw\n")
            marks = {0: "rest", 150: "swing", 550: "", 750: "loop"}
            for row, (t, place) in enumerate(zip(time, position(self.joints(time)), strict=True)):
                if row in marks:
                    out.write(f"# section {marks[row]}".rstrip() + "\n")
                x, y, z = place
                out.write(f"{t:.3f} {x:.6f} {y:.6f} {z:.6f} 0 0.6 0 0.8\n")

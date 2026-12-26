"""Puts what the devices measured in one run on one time, that of the PC, and into one file.

Each table is what the decoder of a device wrote: a row for each measurement, `sent` on the clock of
the device and `received` on that of the PC, then the values. First the clock of each device is
found from the two times. Then a swing of the arm shows how late each device is. In the recording
every value has the time at which it was true. Nobody after this has to know of clocks or delays.
"""

import argparse
import re
from collections.abc import Sequence
from importlib.metadata import version
from pathlib import Path

import numpy as np
import yaml
from numpy.typing import NDArray

from mipe.clocks import CLOCKS, Floats
from mipe.path import beside, find_beginning, read_path
from mipe.recording import Attributes, write_recording
from mipe.swing import LIMIT, find_delay, find_swings

type Table = dict[str, NDArray[np.generic]]

DEVICES = ("imu", "magnetometers", "robot")
COUNTS = ("sensor", "clipped")  # whole numbers without a unit
GAP = 0.1  # s, no device is silent for so long while all is well
ANOTHER_PATH = 1e-3  # m, rms. The arm keeps to its path within a tenth of that


def read_table(file: Path) -> Table:
    """The columns by name and unit. angle_x, angle_y and angle_z [rad] become one, angle [rad]."""
    with file.open() as lines:
        names = lines.readline().strip().split(",")
    whole = [name.endswith("[ns]") or name in COUNTS for name in names]
    kinds = [
        (name, "i8" if is_whole else "f8") for name, is_whole in zip(names, whole, strict=True)
    ]
    rows = np.loadtxt(file, delimiter=",", skiprows=1, dtype=kinds, ndmin=1)
    parts: dict[str, list[NDArray[np.generic]]] = {}
    for name in names:
        parts.setdefault(re.sub(r"_[xyzw1-6]\b", "", name), []).append(rows[name])
    return {
        name: columns[0] if len(columns) == 1 else np.column_stack(columns)
        for name, columns in parts.items()
    }


def nanoseconds(seconds: Floats) -> NDArray[np.int64]:
    return np.round(seconds * 1e9).astype(np.int64)


def to_pc(table: Table, clock: str) -> float:
    """Gives the table its time on the clock of the PC, still with the delay. Returns the drift."""
    sent, received = table["sent [ns]"].astype(np.int64), table["received [ns]"].astype(np.int64)
    offset, drift = CLOCKS[clock]((sent - sent[0]) * 1e-9, (received - received[0]) * 1e-9)

    def on_pc(times: NDArray[np.int64]) -> NDArray[np.int64]:
        since = times - int(sent[0])
        return int(received[0]) + since + nanoseconds(offset + drift * 1e-9 * since)

    table["time [ns]"] = on_pc(sent)
    if "duration [ns]" in table:  # a motion begins where the last one ended, to the nanosecond
        table["duration [ns]"] = on_pc(sent) - on_pc(sent - table["duration [ns]"].astype(np.int64))
    return drift


def find_gaps(table: Table) -> Floats:
    """How long the device was silent each time [s]."""
    time = table["time [ns]"].astype(np.int64)
    if "duration [ns]" in table:
        silence = (time - table["duration [ns]"].astype(np.int64))[1:] - time[:-1]
        return silence[silence > 0] * 1e-9
    silence = np.diff(time)
    return silence[silence > GAP * 1e9] * 1e-9


def delays_from_swings(tables: dict[str, Table]) -> dict[str, float]:
    """How late each device is behind the IMU [s], the mean of all swings in the run."""
    zero = tables["imu"]["time [ns]"].astype(np.int64)[0]
    time = {name: (tables[name]["time [ns]"].astype(np.int64) - zero) * 1e-9 for name in DEVICES}
    joints = tables["robot"]["joint [rad]"].astype(np.float64)
    found = []
    for joint, start, end in find_swings(time["robot"], joints):
        during = {name: (at > start + LIMIT) & (at < end - LIMIT) for name, at in time.items()}
        whole = (time["robot"] >= start) & (time["robot"] <= end)
        angle_time, angle = time["robot"][whole], joints[whole, joint]

        turned = np.cumsum(tables["imu"]["angle [rad]"].astype(np.float64)[during["imu"]], axis=0)
        imu = find_delay(angle_time, angle, [(time["imu"][during["imu"]], turned)])

        ids, field = tables["magnetometers"]["sensor"], tables["magnetometers"]["field [T]"]
        usable = during["magnetometers"] & (tables["magnetometers"]["clipped"] == 0)
        of_each = [usable & (ids == sensor) for sensor in np.unique(ids[usable])]
        sensors = [
            (time["magnetometers"][rows], field[rows].astype(np.float64)) for rows in of_each
        ]
        magnetometers = find_delay(angle_time, angle, sensors)

        found.append({"imu": 0.0, "magnetometers": magnetometers - imu, "robot": -imu})
        print(f"swing     joint {joint + 1}, {start:.1f} to {end:.1f} s: {in_words(found[-1])}")
    if not found:
        raise SystemExit(
            "mipe-sync: no swing in this run, so nobody knows how late the devices are\n"
            "--delays takes the numbers of another run with the same devices"
        )
    return {name: float(np.mean([delays[name] for delays in found])) for name in DEVICES}


def in_words(delays: dict[str, float]) -> str:
    return ", ".join(
        f"{name} {1e3 * abs(delays[name]):.2f} ms {'late' if delays[name] > 0 else 'early'}"
        for name in ("magnetometers", "robot")
    )


def find_sections(path: Path, robot: Table) -> Table:
    """The sections of the path, at the times when the arm drove them."""
    plan = read_path(path)
    time, position = robot["time [ns]"].astype(np.int64), robot["position [m]"].astype(np.float64)
    since = (time - time[0]) * 1e-9
    try:
        beginning = find_beginning(plan, since, position)
    except ValueError as error:
        raise SystemExit(f"mipe-sync: {error}") from error
    off = beside(plan, beginning, since, position)
    rms = float(np.sqrt(np.square(off).mean()))
    if rms > ANOTHER_PATH:
        raise SystemExit(
            f"mipe-sync: the arm did not drive this path, it was {1e3 * off.max():.0f} mm beside it"
        )
    print(
        f"path      begins {beginning:.2f} s after the first report. "
        f"The robot is {1e3 * rms:.2f} mm beside it, {1e3 * off.max():.2f} mm at most"
    )

    def on_pc(times: list[float]) -> NDArray[np.int64]:
        return int(time[0]) + nanoseconds(beginning + np.array(times))

    return {
        "name": np.array([section.name for section in plan.sections], dtype=object),
        "start [ns]": on_pc([section.start for section in plan.sections]),
        "end [ns]": on_pc([section.end for section in plan.sections]),
    }


def parse(arguments: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="mipe-sync", description=(__doc__ or "").partition("\n")[0]
    )
    for name in DEVICES:
        parser.add_argument(
            f"--{name}",
            type=Path,
            nargs="+",
            required=True,
            metavar=("TABLE.csv", "REPORT.yaml"),
            help="its table, and what its decoder said of it, which becomes attributes",
        )
    parser.add_argument("--path", type=Path, help="that the arm drove, with the sections in it")
    parser.add_argument("--clock", choices=CLOCKS, default="line", help="the way to find a clock")
    parser.add_argument(
        "--delays",
        type=float,
        nargs=2,
        metavar=("MAGNETOMETERS", "ROBOT"),
        help="behind the IMU, in s, for a run without a swing",
    )
    parser.add_argument("--output", type=Path, required=True, metavar="RECORDING.h5")
    options = parser.parse_args(arguments)
    for name in DEVICES:
        if len(getattr(options, name)) > 2:
            parser.error(f"--{name} takes a table and a report, no more")
    return options


def main(arguments: Sequence[str] | None = None) -> None:
    options = parse(arguments)
    files: dict[str, list[Path]] = {name: getattr(options, name) for name in DEVICES}
    tables = {name: read_table(table) for name, (table, *_) in files.items()}

    drifts = {name: to_pc(table, options.clock) for name, table in tables.items()}
    ppm = (
        f"{name} {1e6 * abs(drift):.1f} ppm {'slow' if drift > 0 else 'fast'}"
        for name, drift in drifts.items()
    )
    print(f"clocks    {', '.join(ppm)}")

    if options.delays:
        delays = dict(zip(DEVICES, (0.0, *options.delays), strict=True))
    else:
        delays = delays_from_swings(tables)
    print(f"taken     {in_words(delays)}")
    for name, table in tables.items():
        table["time [ns]"] = table["time [ns]"].astype(np.int64) - round(delays[name] * 1e9)

    sections: Table = {name: np.array([]) for name in ("name", "start [ns]", "end [ns]")}
    if options.path:
        sections = find_sections(options.path, tables["robot"])
        print(f"sections  {', '.join(sections['name'].astype(str)) or 'none'}")

    attributes: dict[str, Attributes] = {}
    for name, (_, *report) in files.items():
        gaps = find_gaps(tables[name])
        said = yaml.safe_load(report[0].read_text()) if report else {}
        attributes[name] = {**said, "gaps": len(gaps), "missing [s]": float(gaps.sum())}
        if len(gaps):
            print(f"silent    {name} {len(gaps)} times, {gaps.max():.3f} s at most")

    sources = [str(file) for some in files.values() for file in some]
    sources += [str(options.path)] if options.path else []
    made = f"mipe-sync {version('mipe')} from {', '.join(sources)}"
    write_recording(options.output, {**tables, "robot/sections": sections}, attributes, made)
    counts = ", ".join(f"{name} {len(table['time [ns]'])}" for name, table in tables.items())
    print(f"rows      {counts}\n-> {options.output}")

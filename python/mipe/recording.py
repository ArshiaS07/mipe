"""Writes recording.h5. docs/recording.md describes the file."""

from collections.abc import Mapping
from pathlib import Path

import h5py
import numpy as np
from numpy.typing import NDArray

SCHEMA = "mipe/recording"
VERSION = 1

type Columns = Mapping[str, NDArray[np.generic]]
type Attributes = Mapping[str, str | int | float]

# The data sets of each group with their units, and the type of their numbers.
CONTENTS = {
    "imu": {
        "time [ns]": "i8",
        "duration [ns]": "i8",
        "angle [rad]": "f8",
        "velocity [m/s]": "f8",
        "clipped": "u1",
    },
    "magnetometers": {"time [ns]": "i8", "sensor": "u1", "field [T]": "f8", "clipped": "u1"},
    "robot": {"time [ns]": "i8", "position [m]": "f8", "rotation": "f8"},
    "robot/sections": {"name": h5py.string_dtype(), "start [ns]": "i8", "end [ns]": "i8"},
}


def write_recording(
    file: Path, groups: Mapping[str, Columns], attributes: Mapping[str, Attributes], made: str
) -> None:
    """Columns that the file has no place for are left out. `made` says by what, and from what."""
    with h5py.File(file, "w") as f:
        f.attrs.update(schema=SCHEMA, version=VERSION, made=made)
        for name, data_sets in CONTENTS.items():
            group = f.create_group(name)
            group.attrs.update(attributes.get(name, {}))
            for column, kind in data_sets.items():
                word, _, unit = column.partition(" ")
                values = groups[name][column]
                data = group.create_dataset(
                    word, data=values, dtype=kind, chunks=True, compression="gzip", shuffle=True
                )
                if unit:
                    data.attrs["units"] = unit.strip("[]")

"""The example of a recording, testdata/recording.h5, and that the writer still makes the same.

If the format changes, `uv run python tests/test_recording.py` writes the example again.
"""

from pathlib import Path

import h5py
import numpy as np
import pytest

from mipe.recording import write_recording

EXAMPLE = Path(__file__).parents[2] / "testdata" / "recording.h5"
START = 2**53 + 1  # ns, 104 days. A float cannot hold it


def write_example(file: Path) -> None:
    """No two numbers are the same, so that a reader who takes the wrong one is found out."""
    groups = {
        "imu": {
            "time [ns]": START + np.array([0, 2_500_100, 10_000_300]),  # two are missing
            "duration [ns]": np.array([2_500_000, 2_500_100, 2_500_050]),
            "angle [rad]": np.array([[1, 2, 3], [4, 5, 6], [7, 8, 9]]) * 1e-5,
            "velocity [m/s]": np.array([[0.11, 0.12, 24.5], [0.13, 0.14, 24.6], [0.15, 0.16, 24.7]])
            * 1e-3,
            "clipped": np.array([0, 2, 40]),
            "temperature [K]": np.array([298.0, 298.0, 298.0]),  # has no place in the file
        },
        "magnetometers": {
            "time [ns]": START + np.array([1, 1, 12_500_001, 12_500_001]),
            "sensor": np.array([0, 33, 24, 0]),
            "field [T]": np.array([[21, -22, 23], [24, 25, -26], [-27, 28, 29], [-340, 31, 32]])
            * 1e-6,
            "clipped": np.array([0, 0, 0, 1]),
        },
        "robot": {
            "time [ns]": START + np.array([2, 8_500_002]),
            "position [m]": np.array([[-0.41, 0.42, 0.43], [-0.44, 0.45, 0.46]]),
            "rotation": np.array([[0.1, -0.3, 0.3, 0.9], [-0.1, 0.5, -0.5, -0.7]]),
        },
        "robot/sections": {
            "name": np.array(["swing", "Höhe 2"], dtype=object),
            "start [ns]": START + np.array([3, 6_000_003]),
            "end [ns]": START + np.array([5_000_003, 12_000_003]),
        },
    }
    attributes = {
        "imu": {"started": "2026-12-26 09:00:00 UTC", "gaps": 1, "missing [s]": 0.005},
        "magnetometers": {"started": "2026-12-26 09:00:01 UTC", "gaps": 0, "missing [s]": 0.0},
        "robot": {"started": "2026-12-26 09:00:02 UTC", "gaps": 0, "missing [s]": 0.0},
    }
    write_recording(file, groups, attributes, "by hand, an example")


def contents(file: Path) -> dict[str, object]:
    found: dict[str, object] = {}

    def look(name: str, item: h5py.Group | h5py.Dataset) -> None:
        found[name] = dict(item.attrs)
        if isinstance(item, h5py.Dataset):
            found[name] = (dict(item.attrs), item.dtype, item[:].tolist())

    with h5py.File(file) as f:
        look("/", f)
        f.visititems(look)
    return found


def test_the_writer_makes_the_example(tmp_path: Path) -> None:
    write_example(tmp_path / "recording.h5")
    assert contents(tmp_path / "recording.h5") == contents(EXAMPLE)


def test_the_example_is_as_described() -> None:
    with h5py.File(EXAMPLE) as f:
        assert dict(f.attrs) == {
            "schema": "mipe/recording",
            "version": 1,
            "made": "by hand, an example",
        }
        assert {name: sorted(group) for name, group in f.items()} == {
            "imu": ["angle", "clipped", "duration", "time", "velocity"],
            "magnetometers": ["clipped", "field", "sensor", "time"],
            "robot": ["position", "rotation", "sections", "time"],
        }
        assert sorted(f["robot/sections"]) == ["end", "name", "start"]
        assert f["imu/time"].dtype == np.int64
        assert f["imu/time"][0] == START
        assert f["magnetometers/field"].attrs["units"] == "T"
        assert "units" not in f["robot/rotation"].attrs
        assert np.linalg.norm(f["robot/rotation"], axis=1) == pytest.approx(1)
        assert f["robot/sections/name"].asstr()[1] == "Höhe 2"


if __name__ == "__main__":
    write_example(EXAMPLE)

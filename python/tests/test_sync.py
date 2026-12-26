import re
from pathlib import Path

import h5py
import numpy as np
import pytest
from made_up_run import BEFORE, MAGNETOMETERS_LATE, PATH_TIME, ROBOT_EARLY, START, MadeUpRun

from mipe.sync import main


def sync(run: MadeUpRun, *more: str, path: bool = True) -> h5py.File:
    folder, output = run.folder, run.folder / "recording.h5"
    tables = {"imu": "capsule.csv", "magnetometers": "board.csv", "robot": "robot.csv"}
    arguments = [word for name, file in tables.items() for word in (f"--{name}", folder / file)]
    arguments += ["--path", folder / "path.txt"] if path else []
    main([str(word) for word in [*arguments, "--output", output, *more]])
    return h5py.File(output)


def seconds(data: h5py.Dataset) -> np.ndarray:
    """Since the arm began with the path, on the clock of the PC."""
    return (data[:] - START) * 1e-9


def test_every_value_has_the_time_at_which_it_was_true(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with sync(MadeUpRun(tmp_path)) as f:
        imu = np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0025)
        scans = np.repeat(np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0125), 3)
        states = np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0085)
        assert seconds(f["imu/time"]) == pytest.approx(imu, abs=0.05e-3)
        true = scans - MAGNETOMETERS_LATE
        assert seconds(f["magnetometers/time"]) == pytest.approx(true, abs=0.2e-3)
        assert seconds(f["robot/time"]) == pytest.approx(states + ROBOT_EARLY, abs=0.2e-3)
    said = capsys.readouterr().out
    assert "imu 33.8 ppm fast, magnetometers 9.0 ppm slow, robot 54.3 ppm slow" in said
    assert said.count("swing     joint 1, ") == 1
    assert re.search(r"taken     magnetometers 13\.\d\d ms late, robot 24\.\d\d ms early", said)


def test_a_motion_begins_where_the_last_one_ended(tmp_path: Path) -> None:
    with sync(MadeUpRun(tmp_path)) as f:
        time, duration = f["imu/time"][:], f["imu/duration"][:]
        assert np.array_equal(time[1:] - duration[1:], time[:-1])
        assert f["imu"].attrs["gaps"] == 0


def test_the_values_stay_as_they_were(tmp_path: Path) -> None:
    with sync(MadeUpRun(tmp_path)) as f:
        assert f["magnetometers/sensor"][:4].tolist() == [0, 7, 24, 0]
        assert f["magnetometers/field"][0, 0] == -4e-4
        assert f["magnetometers/clipped"][:4].tolist() == [1, 0, 0, 0]
        assert f["imu/velocity"][5].tolist() == [0.001, 0.002, 0.0245]
        assert f["robot/position"][0].tolist() == [0.47, 0, 0.4]
        assert f["robot/rotation"][0].tolist() == [0, 0.6, 0, 0.8]
        assert set(f["robot"]) == {"time", "position", "rotation", "sections"}


def test_the_sections_have_the_times_at_which_they_were_driven(tmp_path: Path) -> None:
    with sync(MadeUpRun(tmp_path)) as f:
        assert f["robot/sections/name"].asstr()[:].tolist() == ["rest", "swing", "loop"]
        assert seconds(f["robot/sections/start"]) == pytest.approx([0, 3, 15], abs=2e-3)
        assert seconds(f["robot/sections/end"]) == pytest.approx([3, 11, 40], abs=2e-3)


def test_a_silence_is_counted_and_not_filled(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with sync(MadeUpRun(tmp_path, silent=(20, 20.4525))) as f:
        assert f["imu"].attrs["gaps"] == 1
        assert f["imu"].attrs["missing [s]"] == pytest.approx(0.4525, abs=0.003)
        assert f["robot"].attrs["gaps"] == 0
    assert "silent    imu 1 times, 0.45" in capsys.readouterr().out


def test_what_a_decoder_said_becomes_attributes(tmp_path: Path) -> None:
    run = MadeUpRun(tmp_path)
    report = tmp_path / "board.yaml"
    report.write_text("started: 2026-12-07 15:22:30 UTC\ntorn: 987\nrange [T]: 3.4e-4\n")
    with sync(run, "--magnetometers", str(tmp_path / "board.csv"), str(report)) as f:
        said = dict(f["magnetometers"].attrs)
        assert said["started"] == "2026-12-07 15:22:30 UTC"
        assert said["torn"] == 987
        assert said["gaps"] == 0
        assert "board.yaml" in f.attrs["made"]


def test_without_a_swing_somebody_has_to_give_the_delays(tmp_path: Path) -> None:
    run = MadeUpRun(tmp_path, swings=False)
    with pytest.raises(SystemExit, match="no swing in this run"):
        sync(run)
    assert not (tmp_path / "recording.h5").exists()
    with sync(run, "--delays", "0.0136", "-0.0242") as f:
        assert seconds(f["robot/time"])[0] == pytest.approx(-BEFORE + ROBOT_EARLY, abs=0.05e-3)
        first = seconds(f["magnetometers/time"])[0]
        assert first == pytest.approx(-BEFORE - MAGNETOMETERS_LATE, abs=0.05e-3)


def test_another_path_is_refused(tmp_path: Path) -> None:
    run = MadeUpRun(tmp_path)
    lines = (tmp_path / "path.txt").read_text().replace(" 0.47", " 0.48")
    (tmp_path / "path.txt").write_text(lines)
    with pytest.raises(SystemExit, match="did not drive this path"):
        sync(run)
    assert not (tmp_path / "recording.h5").exists()


def test_a_run_needs_no_path(tmp_path: Path) -> None:
    with sync(MadeUpRun(tmp_path), path=False) as f:
        assert len(f["robot/sections/name"]) == 0


def test_the_clock_can_be_found_in_another_way(tmp_path: Path) -> None:
    with sync(MadeUpRun(tmp_path), "--clock", "least-squares") as f:
        late = seconds(f["imu/time"]) - np.arange(-BEFORE, PATH_TIME + BEFORE, 0.0025)
        assert late.mean() == pytest.approx(0.5e-3, abs=0.05e-3)

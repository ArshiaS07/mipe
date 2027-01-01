from pathlib import Path

import numpy as np
import pytest

from mipe.path import Plan, Section, beside, find_beginning, read_path

TEXT = """\
# # The text of the run. A line about its sections is no section.
# sections: [{shape: swing}]
# section the names are here, but this one has no waypoint of its own
# section swing
0 0.1 0.2 0.3 0 0 0 1
1.5 0.1 0.25 0.3 0 0 0 1

# section
2 0.1 0.2 0.3 0 0 0 1
# section last one
4 0.2 0.2 0.3 0 0 0 1
6 0.3 0.2 0.3 0 0 0 1
"""


def test_a_section_goes_from_its_line_to_the_next_one(tmp_path: Path) -> None:
    file = tmp_path / "path.txt"
    file.write_text(TEXT)
    plan = read_path(file)
    assert plan.time.tolist() == [0, 1.5, 2, 4, 6]
    assert plan.position[1].tolist() == [0.1, 0.25, 0.3]
    assert plan.sections[1:] == [Section("swing", 0, 2), Section("last one", 4, 6)]
    assert plan.sections[0].start == plan.sections[0].end


def test_the_end_of_the_path_may_be_marked(tmp_path: Path) -> None:
    file = tmp_path / "path.txt"
    file.write_text(TEXT + "# section\n")
    assert read_path(file).sections[-1] == Section("last one", 4, 6)


def test_the_example_has_what_is_in_it() -> None:
    plan = read_path(Path(__file__).parents[2] / "testdata" / "path.txt")
    assert plan.time.tolist() == [0, 2, 4.5, 4.75, 6, 7.5, 9, 10.5, 12.123456, 13]
    assert plan.position[2].tolist() == [-0.4484, -0.1575, 0.397]
    assert plan.position[4].tolist() == [-0.3985822, -0.1916097, 0.3712315]
    assert plan.sections == [
        Section("rest", 0, 2),
        Section("without a waypoint of its own", 4.75, 4.75),
        Section("Höhe 2", 4.75, 12.123456),
        Section("back", 12.123456, 13),
    ]


def test_a_path_needs_no_sections(tmp_path: Path) -> None:
    file = tmp_path / "path.txt"
    file.write_text("0 0 0 0 0 0 0 1\n1 1 0 0 0 0 0 1\n")
    assert read_path(file).sections == []


def loop(time: np.ndarray) -> np.ndarray:
    a = 2 * np.pi * np.clip(time, 0, 30) / 30
    return np.column_stack([0.1 * np.sin(a), 0.05 * np.sin(2 * a), 0.4 + 0.02 * np.cos(3 * a)])


PLAN = Plan(np.arange(0, 30.01, 0.02), loop(np.arange(0, 30.01, 0.02)), [])


@pytest.mark.parametrize("beginning", [0.0, 12.3456, 59.9])
def test_the_beginning_is_found_from_the_places(beginning: float) -> None:
    time = np.arange(0, 90, 0.0085)
    found = find_beginning(PLAN, time, loop(time - beginning))
    assert found == pytest.approx(beginning, abs=1e-4)
    assert beside(PLAN, found, time, loop(time - beginning)).max() < 1e-5


def test_only_the_time_of_the_path_counts() -> None:
    time = np.arange(0, 90, 0.0085)
    places = loop(time - 40)
    places[time < 39] += 0.3  # the arm came from somewhere else
    found = find_beginning(PLAN, time, places)
    assert found == pytest.approx(40, abs=1e-4)
    assert len(beside(PLAN, found, time, places)) == pytest.approx(30 / 0.0085, abs=2)


def test_a_path_can_be_too_long() -> None:
    time = np.arange(0, 20, 0.0085)
    with pytest.raises(ValueError, match="longer than the recording"):
        find_beginning(PLAN, time, loop(time))

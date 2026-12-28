from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from mipe.path import read_path
from mipe.plan import (
    STEP,
    UP,
    Lab,
    Motion,
    draw,
    draw_down,
    draw_section,
    drive,
    flange,
    join,
    lowest,
    main,
    read_lab,
    rest,
    swing,
    tumble,
    weave,
)

ROOT = Path(__file__).parents[2]
RUNS = ("calibration", "estimation")
LAB_TEXT = """\
origin: [-445, -90, 350]
lowest: 340
turn: 90
magnet: [40, -5, 250]
tool: {from: [-10, -15, 0], to: [50, 15, 255]}
"""
LAB = Lab(
    origin=np.array([-0.445, -0.09, 0.35]),
    lowest=0.34,
    turn=np.pi / 2,
    magnet=np.array([0.04, -0.005, 0.25]),
    corners=np.array(
        [[x, y, z] for x in (-0.01, 0.05) for y in (-0.015, 0.015) for z in (0, 0.255)]
    ),
)


def lengths(vectors: np.ndarray) -> np.ndarray:
    return np.linalg.norm(vectors, axis=1)


def speeds(motion: Motion) -> tuple[np.ndarray, np.ndarray]:
    """Of the magnet [m/s], and of the tool's turning [rad/s]."""
    step = np.diff(motion.time)
    turned = (motion.tool[:-1].inv() * motion.tool[1:]).magnitude()
    return lengths(np.diff(motion.magnet, axis=0)) / step, turned / step


def corner_heights(motion: Motion) -> np.ndarray:
    """Of the eight corners of the tool, a row for each time [m]."""
    heights = [motion.tool.apply(corner)[:, 2] for corner in LAB.corners]
    return flange(motion, LAB)[:, [2]] + np.column_stack(heights)


def rests(motion: Motion) -> tuple[np.ndarray, Rotation]:
    """How long the motion rests [s], each time, and the attitudes meanwhile."""
    rows = np.flatnonzero(np.diff(motion.time) > 2 * STEP)
    return np.diff(motion.time)[rows], motion.tool[rows]


def test_a_lab_is_read_in_metres_and_radians(tmp_path: Path) -> None:
    file = tmp_path / "lab.yaml"
    file.write_text(LAB_TEXT)
    lab = read_lab(file)
    assert lab.origin == pytest.approx(LAB.origin)
    assert lab.magnet == pytest.approx(LAB.magnet)
    assert lab.corners == pytest.approx(LAB.corners)
    assert (lab.lowest, lab.turn) == pytest.approx((LAB.lowest, LAB.turn))


def test_the_flange_hangs_as_the_pendant_says() -> None:
    # rx 180, ry 0, rz 90: x of the flange is y of the base, y is x, and z looks down
    axes = LAB.hanging.apply(np.eye(3))
    assert axes == pytest.approx(np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]]), abs=1e-12)
    assert LAB.centre == pytest.approx([-0.45, -0.05, 0.1])


@pytest.mark.parametrize(
    ("motion", "height"),
    [
        (swing(LAB), 0.015),
        (rest(LAB, seconds=2, height=0.14), 0.14),
        (weave(LAB, height=[0.03, 0.08]), 0.03),
        (tumble(LAB), 0.1),
    ],
    ids=["swing", "rest", "weave", "tumble"],
)
def test_a_shape_begins_and_ends_at_rest_hanging_over_the_centre(
    motion: Motion, height: float
) -> None:
    for at in (0, -1):
        assert motion.magnet[at] == pytest.approx(LAB.centre + height * UP, abs=1e-9)
        assert (LAB.hanging.inv() * motion.tool[at]).magnitude() < 1e-9
    moving, turning = speeds(motion)
    assert max(moving[0], moving[-1]) <= 0.03 * moving.max()
    assert max(turning[0], turning[-1]) <= 0.03 * turning.max()


def test_a_swing_turns_joint_1_alone() -> None:
    motion = swing(LAB, angle=np.radians(4), period=2, times=3)
    turned = np.unwrap(np.arctan2(motion.magnet[:, 1], motion.magnet[:, 0]))
    turned -= turned[0]
    assert motion.time[-1] == pytest.approx(6)
    assert (turned.min(), turned.max()) == pytest.approx(np.radians([-4, 4]), rel=1e-3)
    assert np.count_nonzero(np.diff(np.sign(np.diff(turned)))) == 6
    steady = np.radians(4) * np.pi**2  # rad/s^2, of a sine with this angle and period
    assert np.abs(np.diff(turned, n=2)).max() / STEP**2 < 4 * steady
    # whoever turns with the joint sees nothing move
    back = Rotation.from_rotvec(np.multiply.outer(-turned, [0, 0, 1]))
    assert np.ptp(back.apply(motion.magnet), axis=0).max() < 1e-12
    assert np.ptp(back.apply(flange(motion, LAB)), axis=0).max() < 1e-12


def test_a_curve_is_driven_at_the_speed_that_was_asked_for() -> None:
    def line(u: np.ndarray) -> tuple[np.ndarray, Rotation]:
        return np.multiply.outer(u**2, [0.3, 0.4, 0]), Rotation.identity(len(u))

    motion = drive(line, 0, 1, speed=0.05, turning=1)
    moving, _ = speeds(motion)
    assert motion.time[-1] == pytest.approx(0.5 / 0.05 + 1, abs=STEP)
    assert np.diff(motion.time) == pytest.approx(STEP)
    between = (motion.time[1:] + motion.time[:-1]) / 2
    ramp = np.minimum(1, np.minimum(between, motion.time[-1] - between))
    assert moving == pytest.approx(0.05 * (1 - np.cos(np.pi * ramp)) / 2, abs=2e-4)


def test_a_short_curve_is_driven_more_slowly_and_not_more_suddenly() -> None:
    def line(u: np.ndarray) -> tuple[np.ndarray, Rotation]:
        return np.multiply.outer(u, [0.01, 0, 0]), Rotation.identity(len(u))

    motion = drive(line, 0, 1, speed=0.05, turning=1)
    assert motion.time[-1] == pytest.approx(2)
    assert speeds(motion)[0].max() == pytest.approx(0.01, rel=1e-3)
    assert np.isfinite(drive(line, 0, 0, speed=0.05, turning=1).magnet).all()


def test_moving_and_turning_share_the_time() -> None:
    motion = weave(LAB, height=[0, 0.04], speed=0.06, turning=np.radians(30))
    moving, turning = speeds(motion)
    pace = np.hypot(moving / 0.06, turning / np.radians(30))[100:-100]
    assert pace == pytest.approx(1, rel=1e-2)
    assert moving.max() <= 0.06
    assert turning.max() <= np.radians(30)


def test_a_weave_keeps_the_corners_of_the_tool_to_its_heights() -> None:
    motion = weave(LAB, height=[0.02, 0.06], lean=np.radians(25))
    lowest_corner = (
        corner_heights(motion).min(axis=1) - corner_heights(rest(LAB, seconds=1, height=0)).min()
    )
    assert lowest_corner.min() == pytest.approx(0.02, abs=1e-4)
    assert lowest_corner.max() == pytest.approx(0.06, abs=1e-4)


def test_a_weave_fills_its_box_and_leans_to_all_sides() -> None:
    motion = weave(LAB, height=[0, 0.04], size=[0.12, 0.08], loops=[5, 4, 3])
    beside = motion.magnet - LAB.centre
    assert np.ptp(beside, axis=0)[:2] == pytest.approx([0.12, 0.08], rel=1e-3)
    crossed = [np.count_nonzero(np.diff(np.sign(beside[10:-10, axis]))) for axis in (0, 1)]
    assert crossed == [2 * 5 - 1, 2 * 4 - 1]
    down = motion.tool.apply([0, 0, 1])
    assert np.degrees(np.arccos(-down @ UP)).max() == pytest.approx(28, abs=1)
    for axis in (0, 1):
        assert down[:, axis].min() < -0.3
        assert down[:, axis].max() > 0.3


def test_a_tumble_leaves_the_flange_where_it_is_and_leans_away_from_the_robot() -> None:
    motion = tumble(LAB)
    assert np.ptp(flange(motion, LAB), axis=0).max() < 1e-12
    away = np.array([*LAB.origin[:2], 0]) / np.linalg.norm(LAB.origin[:2])
    down = motion.tool.apply([0, 0, 1])
    assert (down @ away).min() > -1e-9
    assert (down @ away).max() == pytest.approx(1, abs=1e-4)
    assert np.abs(down @ np.cross(away, UP)).max() < 1e-9


def test_a_tumble_rests_once_in_every_attitude() -> None:
    leans, turns = np.radians([0, 60, 100]), np.radians([-120, -40, 40, 120, 170, 10])
    lasted, attitudes = rests(tumble(LAB, leans=leans, turns=turns, seconds=2.5))
    assert lasted == pytest.approx(2.5)
    assert len(lasted) == 3 * 6 + 1  # the last one hangs
    away = np.append(LAB.origin[:2], 0) / np.linalg.norm(LAB.origin[:2])
    aside = np.cross(away, [0, 0, 1])
    for lean in leans:
        for turn in turns:
            wanted = Rotation.from_rotvec(lean * aside) * Rotation.from_rotvec([0, 0, turn])
            off = (attitudes.inv() * wanted * LAB.hanging).magnitude()
            assert np.count_nonzero(off < 1e-6) == 1


def test_both_angles_change_from_one_rest_of_a_tumble_to_the_next() -> None:
    _, attitudes = rests(tumble(LAB))
    steps = (attitudes[:-1].inv() * attitudes[1:]).as_rotvec()
    axes = steps / lengths(steps)[:, None]
    assert lengths(steps).min() > np.radians(39)
    assert np.linalg.svd(axes, compute_uv=False).min() > 1  # they do not lie in a plane
    down = attitudes.inv().apply(-UP)
    assert down.min(axis=0).max() < -0.3  # gravity pulls at every axis from both sides
    assert down.max(axis=0).min() > 0.3


@pytest.mark.parametrize(
    ("text", "same"),
    [
        ({"shape": "swing", "height": 30, "angle": 3}, swing(LAB, height=0.03, angle=np.pi / 60)),
        (
            {"shape": "weave", "height": [10, 20], "size": [50, 60], "lean": 9, "turn": 18}
            | {"speed": 30, "turning": 36},
            weave(
                LAB,
                height=[0.01, 0.02],
                size=[0.05, 0.06],
                lean=np.pi / 20,
                turn=np.pi / 10,
                speed=0.03,
                turning=np.pi / 5,
            ),
        ),
        (
            {"shape": "tumble", "leans": [0, 60], "turns": [-90, 45]},
            tumble(LAB, leans=np.array([0, np.pi / 3]), turns=np.array([-np.pi / 2, np.pi / 4])),
        ),
    ],
    ids=["swing", "weave", "tumble"],
)
def test_the_numbers_of_a_text_are_in_mm_and_degrees(text: dict[str, Any], same: Motion) -> None:
    name, motion = draw_section(LAB, **text)
    assert name == text["shape"]
    assert motion.time == pytest.approx(same.time)
    assert motion.magnet == pytest.approx(same.magnet)
    assert (motion.tool.inv() * same.tool).magnitude().max() < 1e-9


def test_motions_are_joined_without_a_gap() -> None:
    one, other = rest(LAB, seconds=2), rest(LAB, seconds=3)
    both = join([one, other, one])
    assert both.time.tolist() == [0, 2, 5, 7]
    assert len(both.magnet) == len(both.tool) == 4


def test_the_lowest_height_counts_every_corner_as_the_pendant_would_show_it() -> None:
    assert lowest(rest(LAB, seconds=1, height=0.03), LAB) == pytest.approx(0.38)
    for motion in (tumble(LAB), swing(LAB), weave(LAB, height=[0, 0.04])):
        hanging = LAB.hanging.apply(LAB.corners)[:, 2].min()
        assert lowest(motion, LAB) == pytest.approx(corner_heights(motion).min() - hanging)


def test_the_origin_moves_the_whole_path_up() -> None:
    higher = replace(LAB, origin=LAB.origin + 0.123 * UP)
    run = ROOT / "runs/calibration.yaml"
    for (_, one), (_, other) in zip(draw(run, LAB), draw(run, higher), strict=True):
        assert other.magnet - one.magnet == pytest.approx(np.tile(0.123 * UP, (len(one.magnet), 1)))
        assert (one.tool.inv() * other.tool).magnitude().max() < 1e-12


def test_the_way_down_ends_at_the_origin() -> None:
    [(_, down)] = draw_down(LAB)
    assert flange(down, LAB)[-1] == pytest.approx(LAB.origin)
    assert np.ptp(flange(down, LAB), axis=0) == pytest.approx([0, 0, 0.1], abs=1e-9)
    assert flange(down, LAB)[0, 2] == pytest.approx(0.45)


def plan(folder: Path, run: str, lab: str = LAB_TEXT, *options: str) -> Path:
    (folder / "run.yaml").write_text(run)
    (folder / "lab.yaml").write_text(lab)
    names = [str(folder / name) for name in ("run.yaml", "lab.yaml", "path.txt")]
    main([names[0], "--lab", names[1], "--output", names[2], *options])
    return folder / "path.txt"


RUN_TEXT = """\
sections:
  - {shape: rest, name: a long rest, seconds: 4}
  - {shape: weave, height: [20, 30], loops: [1, 2, 1], speed: 90, turning: 60}
"""


def run_text(folder: Path) -> Path:
    (folder / "run.yaml").write_text(RUN_TEXT)
    return folder / "run.yaml"


def test_the_path_is_written_for_the_flange(tmp_path: Path) -> None:
    rows = np.loadtxt(plan(tmp_path, RUN_TEXT))
    tool = Rotation.from_quat(rows[:, 4:])
    drawn = join([motion for _, motion in draw(run_text(tmp_path), LAB)])
    assert rows[:, 0] == pytest.approx(drawn.time, abs=1e-6)
    assert rows[:, 1:4] + tool.apply(LAB.magnet) == pytest.approx(drawn.magnet, abs=1e-6)
    assert (tool.inv() * drawn.tool).magnitude().max() < 1e-6


def test_a_path_has_no_jumps_and_rests_before_each_section(tmp_path: Path) -> None:
    path = read_path(plan(tmp_path, RUN_TEXT))
    drawn = join([motion for _, motion in draw(run_text(tmp_path), LAB)])
    assert [section.name for section in path.sections] == ["a long rest", "weave"]
    resting, weaving = path.sections
    assert resting.end - resting.start == pytest.approx(4)

    moving, turning = speeds(drawn)
    assert moving.max() <= 0.09
    assert turning.max() <= np.radians(60)
    for at in (0, -1):
        assert drawn.magnet[at] == pytest.approx(LAB.centre)
    rows = np.searchsorted(drawn.time, [resting.start, weaving.start, drawn.time[-1]])
    assert np.diff(drawn.time)[rows - 1] == pytest.approx(0.5)
    before = drawn.magnet[: rows[0]]
    assert np.ptp(before, axis=0) == pytest.approx([0, 0, 0.015])


def test_a_path_can_be_drawn_slower(tmp_path: Path) -> None:
    file = plan(tmp_path, RUN_TEXT)
    rows, sections = np.loadtxt(file), read_path(file).sections
    plan(tmp_path, RUN_TEXT, LAB_TEXT, "--speed", "70")
    slower = np.loadtxt(file)
    assert slower[:, 0] == pytest.approx(rows[:, 0] / 0.7, abs=1e-6)
    assert (slower[:, 1:] == rows[:, 1:]).all()
    for one, other in zip(sections, read_path(file).sections, strict=True):
        assert (other.start, other.end) == pytest.approx((one.start / 0.7, one.end / 0.7), abs=1e-6)


@pytest.mark.parametrize("speed", ["0", "-50", "nan"])
def test_a_speed_is_above_0(tmp_path: Path, speed: str) -> None:
    with pytest.raises(SystemExit):
        plan(tmp_path, RUN_TEXT, LAB_TEXT, f"--speed={speed}")
    assert not (tmp_path / "path.txt").exists()


def test_it_says_when_and_how_fast_and_how_much_room(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    resting, weaving = read_path(plan(tmp_path, RUN_TEXT)).sections
    fastest = 1e3 * speeds(draw(run_text(tmp_path), LAB)[3][1])[0].max()
    said = capsys.readouterr().out.splitlines()
    assert said[0] == f"a long rest {resting.start:6.1f} to {resting.end:6.1f} s, up to   0 mm/s"
    assert said[1].endswith(f"{weaving.end:6.1f} s, up to {fastest:3.0f} mm/s")
    assert "the magnet is in x -530 to -370, y -120 to 20, z 100 to 1" in said[2]


def test_a_path_that_is_too_low_is_not_written(tmp_path: Path) -> None:
    with pytest.raises(SystemExit, match=r"flange at 339 mm, but the lab allows 340 mm"):
        plan(tmp_path, RUN_TEXT.replace("[20, 30]", "[-11, 30]"))
    assert not (tmp_path / "path.txt").exists()


def test_the_lowest_height_itself_is_allowed(tmp_path: Path) -> None:
    for height in range(350, 370):  # some of them are a little lower in m, by rounding
        lab = LAB_TEXT.replace(" 350]", f" {height}]").replace("340\nturn", f"{height}\nturn")
        plan(tmp_path, "sections: [{shape: weave, height: [0, 7], loops: [1, 1, 1]}]", lab)


@pytest.mark.parametrize(
    ("section", "says"),
    [
        ("{shape: weav, height: [0, 1]}", "no shape 'weav', only swing, rest, weave, tumble"),
        ("{name: nothing}", "no shape ''"),
        ("{shape: weave, name: near}", "near: missing a required .* 'height'"),
        ("{shape: rest, seconds: 1, hight: 3}", "rest: got an unexpected keyword argument 'hight'"),
    ],
)
def test_a_text_with_a_mistake_is_refused(tmp_path: Path, section: str, says: str) -> None:
    with pytest.raises(SystemExit, match=says):
        plan(tmp_path, f"sections: [{section}]")


@pytest.mark.parametrize("missing", ["origin", "lowest", "turn", "magnet", "tool", "from"])
def test_a_lab_that_leaves_something_out_is_refused(tmp_path: Path, missing: str) -> None:
    lab = LAB_TEXT.replace(missing, "other")
    with pytest.raises(SystemExit, match=f"lab.yaml does not say '{missing}'"):
        plan(tmp_path, RUN_TEXT, lab)


@pytest.mark.parametrize("name", RUNS)
def test_the_runs_of_this_repository_can_be_drawn(tmp_path: Path, name: str) -> None:
    file = plan(
        tmp_path, (ROOT / f"runs/{name}.yaml").read_text(), (ROOT / "testdata/lab.yaml").read_text()
    )
    sections = {section.name: section for section in read_path(file).sections}
    wanted = {
        "calibration": ["swing", "rest", "array", "check", "tumble"],
        "estimation": ["swing", "rest", "near", "middle", "far", "fast", "end"],
    }
    assert list(sections) == wanted[name]
    assert 7 * 60 < np.loadtxt(file)[-1, 0] < 11 * 60

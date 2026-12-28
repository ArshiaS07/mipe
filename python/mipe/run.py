"""One run with the robot: draws the path, takes the arm to the origin, plays the path from there.

It only starts other programs. ec-play asks before each of the two motions, and nobody but the
person at the robot answers. Between the two the arm rests at the origin with its servos off.
"""

import argparse
import shutil
import signal
import subprocess
import time
from collections.abc import Sequence
from pathlib import Path

import yaml

from mipe.plan import add_speed, at_speed, describe, draw, draw_down, read_lab, write

PATIENCE = 5.0  # s, for the first bytes of a recording
FIRST = (
    4096  # bytes. The head of a file is shorter, and every device sends as much in half a second
)

# The file of each device, and what records it. The address from lab.yaml comes after these words.
SERIAL = ["pl-record", "--device"]
RECORDERS = {
    "robot": ("arm.bsr", ["ec-record"]),
    "magnetometers": (
        "board0.bsr",
        [*SERIAL, "magarray", "--baud", "921600", "--dtr", "off", "--rts", "off", "--port"],
    ),
    "capsule": ("capsule.bsr", [*SERIAL, "capsule", "--port"]),
}


def parse(arguments: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="mipe-run", description=(__doc__ or "").partition("\n")[0]
    )
    parser.add_argument("run", type=Path, metavar="RUN.yaml", help="the sections of the path")
    parser.add_argument("--lab", type=Path, required=True, metavar="LAB.yaml", help="where it is")
    parser.add_argument(
        "--output",
        type=Path,
        metavar="FOLDER",
        help="a new one for all files (beside LAB.yaml, called after the time and the run)",
    )
    add_speed(parser)
    return parser.parse_args(arguments)


def start_recorder(device: str, address: str, raw: Path) -> subprocess.Popen[bytes]:
    """Returns when data of the device arrives, so nothing moves without a recording.

    What the recorder says goes to a text beside the file. On the screen it would cover the
    question of ec-play.
    """
    file, command = raw / RECORDERS[device][0], RECORDERS[device][1]
    with file.with_suffix(".txt").open("w") as says:
        recorder = subprocess.Popen([*command, address, file], stderr=says)
    end = time.monotonic() + PATIENCE
    while recorder.poll() is None and time.monotonic() < end:
        if file.exists() and file.stat().st_size > FIRST:
            return recorder
        time.sleep(0.1)
    recorder.send_signal(signal.SIGINT)
    recorder.wait()
    raise SystemExit(f"{last_words(file)}\nno data of the {device}, so the path is not played")


def last_words(file: Path) -> str:
    """The last line of what its recorder said: how long and how much, or what went wrong."""
    return "".join(file.with_suffix(".txt").read_text().splitlines()[-1:])


def main(arguments: Sequence[str] | None = None) -> None:
    options = parse(arguments)
    lab = read_lab(options.lab)
    pieces = at_speed(draw(options.run, lab), options.speed)
    addresses = yaml.safe_load(options.lab.read_text())
    robot = addresses["robot"]
    addresses["robot"] = robot["address"]
    devices = [device for device in RECORDERS if device in addresses]

    called = f"{time.strftime('%Y-%m-%d_%H-%M-%S')}_{options.run.stem}"
    folder = options.output or options.lab.parent / called
    raw = folder / "raw"
    try:
        raw.mkdir(parents=True)
    except FileExistsError as error:
        raise SystemExit(f"{folder} has a run already") from error
    shutil.copyfile(options.run, folder / options.run.name)
    shutil.copyfile(options.lab, folder / "lab.yaml")
    down, path = folder / "down.txt", folder / "path.txt"
    write(down, at_speed(draw_down(lab), options.speed), lab, options.lab)
    write(path, pieces, lab, options.run)

    def play(file: Path) -> None:
        arm = options.lab.parent / robot["arm"]
        if subprocess.run(["ec-play", robot["address"], file, "--arm", arm]).returncode != 0:
            raise SystemExit("the run ends here")

    # Ctrl-C reaches the programs that were started as well. ec-play stops the arm then, which takes
    # a moment, and must not be killed meanwhile.
    signal.signal(signal.SIGINT, lambda *_: None)
    print("=== To the origin: over it first, then straight down", flush=True)
    play(down)
    print(
        "\n=== At the origin, the servos are off. Now is the time to put something under the tool"
    )
    print(f"=== The next yes starts the path:\n{describe(pieces)}\n", flush=True)
    recorders: dict[str, subprocess.Popen[bytes]] = {}
    ended_early: list[str] = []
    try:
        for device in devices:
            recorders[device] = start_recorder(device, addresses[device], raw)
        print(f"recording: {', '.join(devices)}\n", flush=True)
        play(path)
    finally:
        ended_early = [device for device, its in recorders.items() if its.poll() is not None]
        for its in recorders.values():
            its.send_signal(signal.SIGINT)
        for its in recorders.values():
            its.wait()
        print()
        for device in recorders:
            print(f"{device:13s} {last_words(raw / RECORDERS[device][0])}")
    if ended_early:
        raise SystemExit(f"NOT to its end: the recording of the {' and the '.join(ended_early)}")
    print(f"-> {folder}")

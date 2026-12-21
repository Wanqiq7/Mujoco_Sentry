"""Link the ROS dynamics and sensor objects to a test-only virtual SDL view."""
import json
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def build(output):
    directory = ROOT / "build"
    entry = next(e for e in json.loads((directory / "compile_commands.json").read_text())
                 if e["file"].endswith("/tests/gamepad_control_test.cpp"))
    obj = output / "operator_view.o"
    flags = shlex.split(entry["command"])
    flags = flags[:flags.index("-o")]
    subprocess.run([*flags, "-I", ROOT / "native/ros", "-o", obj, "-c",
                    Path(__file__).with_name("operator_view.cpp").resolve()], check=True, cwd=directory)
    commands = subprocess.check_output(["ninja", "-t", "commands", "sentry-ros"],
                                       text=True, cwd=directory)
    link = shlex.split(commands.splitlines()[-1])
    if link[:2] != [":", "&&"] or link[-2:] != ["&&", ":"]:
        raise RuntimeError("Unexpected sentry-ros ninja command")
    view = next(i for i, arg in enumerate(link) if arg.endswith("/ros_view.cpp.o"))
    link[view] = obj
    link[link.index("-o") + 1] = output / "operator-ros"
    subprocess.run(link[2:-2], cwd=directory, check=True)
    return output / "operator-ros"


if __name__ == "__main__":
    print(build(Path(sys.argv[1]).resolve()))

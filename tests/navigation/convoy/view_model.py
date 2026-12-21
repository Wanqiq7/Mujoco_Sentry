"""Inspect a recorded convoy model at spawn without stepping the simulation."""

import argparse
import json
import math
from pathlib import Path
import time

import mujoco as mj
import mujoco.viewer


def load(folder):
    model = mj.MjModel.from_xml_path(str(folder / "sentry.xml"))
    x, y, z, yaw = json.loads((folder / "mission.json").read_text())["spawn"]
    model.key_qpos[0, :7] = x, y, z, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)
    return model, data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", nargs="?", choices=["all", "sw", "ne", "nw"])
    parser.add_argument("--overview", action="store_true")
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parents[3] / "output" / "convoy",
        help="Parent directory of recorded runs",
    )
    args = parser.parse_args()
    root = args.output.resolve()
    path = max(
        (
            p
            for p in root.glob(f"{args.scenario or '*'}-*/sentry.xml")
            if p.with_name("mission.json").is_file()
        ),
        key=lambda p: p.stat().st_mtime_ns,
        default=None,
    )
    if path is None:
        parser.error("No recorded model in " + str(root))
    print(path, flush=True)
    m, d = load(path.parent)
    with mujoco.viewer.launch_passive(m, d) as view:
        with view.lock():
            view.opt.geomgroup[3] = 0
            view.opt.flexgroup[3] = 0
            view.cam.lookat[:] = (
                [14.57, 7.5, 0] if args.overview else d.qpos[:3] + [0, 0, 0.25]
            )
            view.cam.distance = 29 if args.overview else 2.4
            view.cam.azimuth = 90 if args.overview else 135
            view.cam.elevation = -85 if args.overview else -24
        while view.is_running():
            view.sync()
            time.sleep(0.03)

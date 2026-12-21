"""Isolate the installed GICP backend on a previously captured simulation prefix."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import yaml

from isolation import require_local_domain
from tunnel_record import digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--rate", type=float, default=1., choices=[1., .5])
    args = parser.parse_args()
    require_local_domain()
    root = args.recording.resolve()
    run = json.loads((root / "case.json").read_text())
    prefix = Path(os.getenv("NAVIGATION_PREFIX") or Path.home() / "Sentry/navi_minco_bit_jazzy/install").resolve()
    if str(prefix) != run["navigation_prefix"]:
        raise ValueError("Select the same NAVIGATION_PREFIX used for the captured run")
    solver = prefix / "icp_relocalization/lib/icp_relocalization/gicp_node"
    before = root if (root / "navigation-before.json").exists() else root.parent
    audit = json.loads((before / "navigation-before.json").read_text())
    if digest(solver) != audit["files"]["build/icp_relocalization/gicp_node"]["sha256"]:
        raise ValueError("GICP binary differs from initial recording")
    config = yaml.safe_load((root / "gicp.yaml").read_text())
    params = config["gicp_relocalization_node"]["ros__parameters"]
    if digest(Path(params["target_pcd_file"])) != run["sha256"]["share/sentry/assets/worlds/rmuc-2026/map.pcd"]:
        raise ValueError("Prior cloud differs from recording")

    import rclpy
    rclpy.init()
    node = rclpy.create_node("check_solver_domain")
    for _ in range(12):
        rclpy.spin_once(node, timeout_sec=.05)
    if any(n != node.get_name() for n in node.get_node_names()):
        raise RuntimeError("Use an empty domain")
    node.destroy_node()
    rclpy.shutdown()
    output = root / f"backend-{args.rate}-{time.time_ns()}"
    output.mkdir()
    print(output, flush=True)
    params["results"]["path"] = str(output / "registrations.csv")
    (output / "gicp.yaml").write_text(yaml.safe_dump(config))
    (output / "qos.yaml").write_text(yaml.safe_dump({
        "/point_lio/session": {"depth": 1, "history": "keep_last", "durability": "transient_local", "reliability": "reliable"}}))
    command = ["ros2", "bag", "play", str(root / "solver-input"), "--disable-keyboard-controls",
               "--delay", "1", "--playback-duration", "17", "--rate", str(args.rate),
               "--qos-profile-overrides-path", str(output / "qos.yaml"),
               "--topics", "/clock", "/aft_mapped_to_init", "/cloud_registered_full", "/point_lio/session"]
    env = dict(os.environ, ROS_LOG_DIR=str(output / "ros-log"))
    with (output / "console.log").open("x") as log:
        process = subprocess.Popen([solver, "--ros-args", "--params-file", "gicp.yaml"],
                                   cwd=output, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            subprocess.run(command, cwd=output, check=True, env=env, timeout=75, stdout=log,
                           stderr=subprocess.STDOUT)
            time.sleep(.5)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            if process.wait(timeout=10):
                raise RuntimeError("solver did not exit cleanly")


if __name__ == "__main__":
    main()

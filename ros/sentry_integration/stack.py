"""Configure installed navigation nodes using only public parameters."""

import json
import os
from pathlib import Path
import subprocess
import time

import yaml


def navigation_environment(route_dir):
    if not route_dir:
        return os.environ
    paths = [str(route_dir), os.environ.get("LD_LIBRARY_PATH", "")]
    return {**os.environ, "LD_LIBRARY_PATH": os.pathsep.join(filter(None, paths))}


def start_stack(output, phase, world, simulator, navigation_fd, gamepad=False):
    # Like the upstream entry, allow real contacts to settle before IMU bias
    # initialization. Wait on the actual simulation clock, not elapsed wall time.
    import rclpy
    from rosgraph_msgs.msg import Clock

    rclpy.init()
    observer = rclpy.create_node("sentry_localization_start")
    clock = [0.0]
    observer.create_subscription(
        Clock,
        "/clock",
        lambda m: clock.__setitem__(0, m.clock.sec + m.clock.nanosec * 1e-9),
        10,
    )
    # A paused (or very slow) simulator can legitimately take arbitrarily
    # long to warm up. Only time out a missing clock publisher.
    deadline = time.monotonic() + 300
    try:
        while clock[0] < 4.0:
            if simulator.poll() is not None:
                # A bounded run can finish before the localization warm-up.
                # The owner propagates the simulator's actual exit status.
                return None
            if time.monotonic() > deadline:
                if not observer.count_publishers("/clock"):
                    raise RuntimeError("Simulation clock publisher is missing")
                deadline = time.monotonic() + 300
            rclpy.spin_once(observer, timeout_sec=0.1)
    finally:
        observer.destroy_node()
        rclpy.shutdown()
    contract = yaml.safe_load((output / "sensor-contract.yaml").read_text())
    templates = json.loads(Path(f"/proc/self/fd/{navigation_fd}").read_text())
    params = yaml.safe_load(templates["point_lio_sim.yaml"])
    lio = params["/**"]["ros__parameters"]
    geometry = {
        key: [float(v) for v in value] if isinstance(value, list) else float(value)
        for key, value in contract["chassis"].items()
    }
    lio["chassis"] = {
        **geometry,
        "enabled": True,
        "publish_tf": True,
        "rotating_start": world in ("simple", "simple-tunnel", "slalom"),
        "vision_joint_topic": "/sim/gimbal/joint_states",
    }
    if contract.get("publish_lidar_segments"):
        # The IMU is off the rotating yaw axis. Initialize its lever arm from the CAD mount.
        lio["chassis"]["rotating_start"] = True
        lio.update(use_imu_as_input=True, filter_size_surf=0.10, filter_size_map=0.10)
        lio["mapping"].update(
            lidar_time_inte=0.01, gyr_cov_input=1e-6, acc_cov_input=0.001,
            plane_thr=0.01, match_s=1600.0, ivox_grid_resolution=0.30,
        )
        lio["publish"]["full_cloud_hz"] = 20.0
    lio["mapping"]["extrinsic_T"] = [float(v) for v in contract["extrinsic_T"]]
    lio["mapping"]["extrinsic_R"] = [float(v) for v in contract["extrinsic_R"]]
    lio["preprocess"]["blind_center"] = contract["blind_center"]
    lio["preprocess"]["blind"] = 0.65
    lio["runtime_log_path"] = str(output / "lio-log")
    file = output / "point-lio.yaml"
    file.write_text(yaml.safe_dump(params))
    script = Path(__file__).resolve().parents[1] / "navigation.launch.py"
    return subprocess.Popen(
        [os.sys.executable, str(script), str(output), phase, world, str(navigation_fd),
         *(["--gamepad"] if gamepad else [])],
        cwd=output,
        pass_fds=(navigation_fd,),
        env=navigation_environment(templates.get("rmuc_route_dir")),
        start_new_session=True,
    )

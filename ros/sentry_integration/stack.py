"""Configure installed navigation nodes using only public parameters."""

import os
from pathlib import Path
import subprocess
import time

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def start_stack(output, phase, world, simulator):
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
    share = Path(get_package_share_directory("sentry_simulation"))
    params = yaml.safe_load((share / "config/point_lio_sim.yaml").read_text())
    lio = params["/**"]["ros__parameters"]
    geometry = {
        key: [float(v) for v in value] if isinstance(value, list) else float(value)
        for key, value in contract["chassis"].items()
    }
    lio["chassis"] = {
        **geometry,
        "enabled": True,
        "publish_tf": True,
        "vision_frame": "",
    }
    lio["mapping"]["extrinsic_T"] = [float(v) for v in contract["extrinsic_T"]]
    lio["mapping"]["extrinsic_R"] = [float(v) for v in contract["extrinsic_R"]]
    lio["preprocess"]["blind_center"] = contract["blind_center"]
    lio["preprocess"]["blind"] = 0.65
    lio["runtime_log_path"] = str(output / "lio-log")
    file = output / "point-lio.yaml"
    file.write_text(yaml.safe_dump(params))
    script = Path(__file__).resolve().parents[1] / "navigation.launch.py"
    return subprocess.Popen(
        [os.sys.executable, str(script), str(output), phase, world],
        cwd=output,
        env=os.environ,
        start_new_session=True,
    )

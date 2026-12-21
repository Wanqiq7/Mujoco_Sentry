"""Re-evaluate a single cold start without feeding truth back to ROS."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import yaml

from tunnel_localization import MAX_DT, XY_M, YAW_RAD, latest, replay, wrap
from tunnel_run import score_run


def first_fix(frames, registrations):
    """Separate a reported normal fix from offline consistency with chassis truth."""
    normal = trusted = None
    for frame in frames:
        if (frame.get("epoch") is None or not frame.get("estimate") or not frame.get("truth")
                or frame.get("age_s") is None or not 0 <= frame["age_s"] <= MAX_DT):
            continue
        # GICP logs its decision later than the original measurement stamp.
        # Only use decisions already logged at the observer's callback.
        lookup = frame["observed_s"]
        last = next((r for r in reversed(registrations)
                     if r["epoch"] == frame["epoch"] and 0 < r["t"] <= lookup), None)
        if not last or lookup - last["t"] > MAX_DT or last["status"] != "NORMAL" or not last["accepted"]:
            continue
        estimated, truth = frame["estimate"], frame["truth"]
        error = math.dist(estimated[:2], truth[:2])
        angle = wrap(estimated[2] - truth[2])
        fix = dict(t=frame["t"], observed_s=lookup, epoch=frame["epoch"], gicp=last,
                   estimate=estimated, truth=truth, error_m=error, yaw_error_rad=angle)
        normal = normal or fix
        if error <= XY_M and abs(angle) <= YAW_RAD:
            trusted = fix
            break
    return dict(first_normal=normal, first_trusted=trusted)


def jump_recovery(report, frames):
    """Measure first return within error bounds. Missing observations stay unknown."""
    events = []
    for step in report["jumps"]:
        recovered = next((f["t"] for f in frames
                          if step["t"] <= f["t"] <= report["end_s"] and f.get("epoch") is not None
                          and f.get("truth") and f.get("estimate")
                          and f.get("age_s") is not None and 0 <= f["age_s"] <= MAX_DT
                          and math.dist(f["truth"][:2], f["estimate"][:2]) <= XY_M
                          and abs(wrap(f["truth"][2] - f["estimate"][2])) <= YAW_RAD), None)
        events.append(dict(step, recovery_s=None if recovered is None else recovered - step["t"]))
    return events


def endpoint(samples, end_s, goal):
    point = latest(samples, end_s)
    if point and end_s - point[0] <= .006:
        return dict(t=point[0], xy=point[1:3], error_m=math.dist(point[1:3], goal))


def separation_bound(map_odom_xy, truth_xy, odom_sensor, mount):
    """Triangle inequality, independent of unlogged roll and pitch of the alignment."""
    return max(0., math.dist(map_odom_xy, truth_xy) - math.hypot(*odom_sensor) - math.hypot(*mount))


def backend_trials(folder, samples):
    """Only for the reset probe with a captured GICP input bag."""
    import rosbag2_py as bag
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(folder / "solver-input"), storage_id="mcap"),
                bag.ConverterOptions("", ""))
    odom = []
    while reader.has_next():
        name, raw, _ = reader.read_next()
        if name == "/aft_mapped_to_init":
            msg = deserialize_message(raw, Odometry)
            stamp = msg.header.stamp
            p = msg.pose.pose.position
            odom.append([stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, p.z])
    chassis = yaml.safe_load((folder / "sensor-contract.yaml").read_text())["chassis"]
    arm = [math.hypot(*chassis["pivot_xyz"]) + math.hypot(*chassis["mount_to_imu_xyz"])]
    results = []
    for path in sorted(folder.glob("backend-*")):
        trial = dict(trial=path.name, first=None, separation_lower_bound_m=None)
        results.append(trial)
        csv_path = path / "registrations.csv"
        if not csv_path.is_file():
            trial["error"] = "missing solver output"
            continue
        with csv_path.open() as stream:
            row = next((r for r in csv.DictReader(stream) if r["accepted"] == "1"), None)
        if not row:
            continue
        t = float(row["ros_time"])
        xy = [float(row["tx"]), float(row["ty"])]
        trial.update(first=t, stage=row["stage"], map_odom_xy=xy)
        recent = latest(odom, t)
        point = latest(samples, t)
        if recent and t - recent[0] <= MAX_DT and point and t - point[0] <= .006:
            trial.update(odom=recent, truth=point[:3],
                         separation_lower_bound_m=separation_bound(xy, point[1:3], recent[1:], arm))
    return results


def baseline(folder, case):
    # A full simulation reset uses the parent's immutable dependency snapshot.
    root = folder.parent if folder.name.startswith("epoch-") else folder
    audit = json.loads((root / "navigation-before.json").read_text())
    versions = {}
    for name in ("icp_relocalization/gicp_node", "point_lio/libpoint_lio_component.so",
                 "navi2/nav_executor"):
        versions[name] = audit["files"].get("build/" + name, {}).get("sha256")
    configs = {}
    for key in ("point-lio", "gicp", "navigation", "map", "sensor-contract"):
        text = (folder / (key + ".yaml")).read_text().replace(str(folder.resolve()), "<run>")
        text = text.replace(f"run_id: {folder.name}\n", "run_id: <run>\n")
        configs[key] = hashlib.sha256(text.encode()).hexdigest()
    contract = yaml.safe_load((folder / "sensor-contract.yaml").read_text())
    gicp = yaml.safe_load((folder / "gicp.yaml").read_text())["gicp_relocalization_node"]["ros__parameters"]
    return dict(prefix=case["navigation_prefix"], binaries=versions, config_sha256=configs,
                sim=case["sha256"]["libexec/sentry-ros"], spawn=case["spawn"],
                pcd=case["sha256"]["share/sentry/assets/worlds/rmuc-2026/map.pcd"],
                map_origin=yaml.safe_load((folder / "map.yaml").read_text())["origin"],
                sensor_origin=[*contract["origin_xyz"], contract["origin_yaw"]],
                hint=gicp["startup_hint"], mode=gicp["mode"], initial_pose=gicp["initial_pose"],
                bounds=gicp["recovery"]["cold_start_region_bounds"],
                unchanged=json.loads((root / "audit-result.json").read_text())["unchanged"])


def recheck(folder):
    case = json.loads((folder / "case.json").read_text())
    obs = json.loads((folder / "obs.json").read_text())
    score = score_run(folder, case["tunnel"], case["direction"], case["goal"], case["limit"])
    result = replay(folder)
    frames = [f for f in result["frames"] if f["t"] <= result["end_s"]]
    slope = max((f for f in frames if f.get("tilt_deg") and f.get("truth")),
                key=lambda f: abs(f["tilt_deg"][1]), default=None)
    fixes = first_fix(frames, result["gicp"])
    normal, trusted = fixes["first_normal"], fixes["first_trusted"]
    return dict(run=folder.name, epoch=case["epoch"], baseline=baseline(folder, case),
                backend=backend_trials(folder, obs["pos"]) if list(folder.glob("backend-*")) else [],
                goal=case["goal"], terminal=score["state"], crossed=score["crossed"],
                endpoint=endpoint(obs["pos"], result["end_s"], case["goal"]),
                timeline=score["times_s"], resets=result["resets"], onset=result["onset"],
                trusted_after_s=trusted["t"] - normal["t"] if trusted else None, **fixes,
                recovered_s=result["recovered_s"], steepest=slope, verdict=result["verdict"],
                gaps_s=result["gaps_s"], thresholds=result["thresholds"],
                jumps=jump_recovery(result, frames))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    print(json.dumps([recheck(f) for f in parser.parse_args().folders], allow_nan=False, indent=2))

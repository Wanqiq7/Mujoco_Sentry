"""Offline RMUC tunnel diagnostics. All poses are planar (m, m, radians)."""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import re

from tunnel_run import score_run


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# RMUC gicp.yaml tracking.max_odom_step_*. Diagnostic thresholds only.
MAX_DT = .15  # 1.5 periods of the 10 Hz poses
XY_M = .45
YAW_RAD = math.radians(20)


def analyze(rows, exit_s, end_s):
    """One simulation round. Absolute errors identify onset, increments identify jumps."""
    comparisons, jumps = [], []
    onset = recovered = previous = None
    gaps, window = [], []
    seen = False
    offset_at_exit = None
    for row in rows:
        t = row["t"]
        if t > end_s:
            continue
        post = exit_s is not None and t >= exit_s
        invalid = (row["epoch"] is None or not row.get("estimate") or not row.get("truth")
                   or row.get("age_s", 0) is None or not 0 <= row.get("age_s", 0) <= MAX_DT
                   or not all(map(math.isfinite, (*row["estimate"], *row["truth"]))))
        if invalid or previous and (row["epoch"] != previous["epoch"]
                                     or not 0 < t - previous["t"] <= MAX_DT):
            if post:
                gaps.append(t)
            previous = None
        if invalid:
            continue
        x, y, yaw = row["truth"]
        ex, ey, eyaw = row["estimate"]
        error = (ex - x, ey - y, wrap(eyaw - yaw))
        distance = math.hypot(*error[:2])
        current = dict(row, error=error, xy_m=distance)
        offset = distance > XY_M or abs(error[2]) > YAW_RAD
        if post:
            window.append(t)
            if offset_at_exit is None and t - exit_s <= MAX_DT:
                offset_at_exit = offset
        if offset:
            if onset is None:
                if not seen:
                    phase = "after_exit" if post else "first_fix"
                elif previous is None:
                    phase = "after_gap"
                else:
                    phase = "after_exit" if post else "drift"
                onset = dict(phase=phase, before=previous, after=current)
        elif onset and recovered is None:
            recovered = t
        if previous:
            dx, dy, da = previous["error"]
            step = dict(t=t, dt_s=t - previous["t"],
                        xy_m=math.hypot(error[0] - dx, error[1] - dy),
                        yaw_rad=abs(wrap(error[2] - da)))
            comparisons.append(step)
            if post and (step["xy_m"] > XY_M or step["yaw_rad"] > YAW_RAD):
                before = max(previous["xy_m"] / XY_M, abs(da) / YAW_RAD)
                after = max(distance / XY_M, abs(error[2]) / YAW_RAD)
                jumps.append(dict(step, kind="correction" if after < before else "divergence"))
        previous = current
        seen = True
    complete = (len(window) >= 2 and not gaps and window[0] - exit_s <= MAX_DT
                and end_s - window[-1] <= MAX_DT)
    verdict = "jump" if jumps else ("clear" if complete else "insufficient")
    return dict(comparisons=comparisons, verdict=verdict, exit_s=exit_s, end_s=end_s,
                offset_at_exit=offset_at_exit, gaps_s=gaps, complete=complete,
                thresholds=dict(max_dt_s=MAX_DT, max_age_s=MAX_DT, xy_m=XY_M, yaw_rad=YAW_RAD),
                jumps=jumps, onset=onset, recovered_s=recovered)


def latest(series, t):
    i = bisect_right(series, t, key=lambda r: r[0])
    return series[i - 1] if i else None


def aligned(obs, fixes, gicp, slopes, resets):
    """Join at the TF stamp, or at each solver report for legacy recordings."""
    states = [row for row in obs["states"] if row[0] is not None]
    results = [(r["t"], r) for r in gicp if r["t"] > 0]
    for stream in (obs["pos"], states, obs.get("posture", []), results, resets, slopes):
        if any(a[0] > b[0] for a, b in zip(stream, stream[1:])):
            raise ValueError("non-monotonic timestamps, split recording by round")
    frames = [dict(t=t, epoch=None, reset_to=epoch) for t, epoch in resets]
    last_stamp = None
    for fix in fixes or [dict(t=t) for t, _ in results]:
        if "t" not in fix:
            frames.append(dict(fix, t=fix["observed_s"], epoch=None))
            continue
        t = fix["t"]
        if last_stamp == t:
            continue  # polling a cached pose does not create new data
        if last_stamp is not None and t < last_stamp:
            raise ValueError("non-monotonic TF stamps, split recording by round")
        last_stamp = t
        point = latest(obs["pos"], t)
        truth = truth_age = None
        if point and t - point[0] <= .006:
            ts, x, y, _, w, i, j, k = point
            truth = [x, y, math.atan2(2*(w*k + i*j), 1 - 2*(j*j + k*k))]
            truth_age = t - ts
        result = latest(results, t)
        epoch = result[1]["epoch"] if result else None
        reset = latest(resets, t)
        if reset and (not result or result[0] < reset[0] or epoch != reset[1]):
            epoch = None
        frames.append(dict(fix, estimate=fix.get("estimate"), truth=truth, truth_age_s=truth_age,
                           age_s=fix["observed_s"] - t if "observed_s" in fix else None,
                           epoch=epoch, gicp=result[1] if result else None,
                           gicp_age_s=t-result[0] if result else None,
                           posture=latest(obs.get("posture", []), t),
                           tilt_deg=latest(slopes, t), action=latest(states, t)))
    return sorted(frames, key=lambda frame: frame["t"])


def replay(folder):
    """Read one run, including pre-TF historical tunnel-check directories."""
    obs = json.loads((folder / "obs.json").read_text())
    command = json.loads((folder / "run.json").read_text())["command"]
    limit = float(command[command.index("--duration") + 1])
    metadata = folder / "case.json"
    if metadata.exists():
        case = json.loads(metadata.read_text())
        tunnel, direction = case["tunnel"], case["direction"]
        goal = case["goal"]
    else:
        # Historical scripts only exercised low to high ground.
        tunnel = folder.name
        direction = {"home_left": 1, "lower_right": -1, "lower_left": -1, "upper_right": 1}[tunnel]
        # Single-goal legacy logs lack a manifest. Their status is the only
        # remaining goal reference and cannot independently verify identity.
        reported = obs["status"].get("goal") or {}
        goal = [reported.get("x"), reported.get("y")]
    score = score_run(folder, tunnel, direction, goal, limit)
    times = score["times_s"]
    start = times["sent"]
    end = times["terminal"] if times["terminal"] is not None else limit
    csv_path = folder / "simulation.csv"
    with csv_path.open() as stream:
        slopes = [(float(r["t_s"]), float(r["tilt_deg"])) for r in csv.DictReader(stream)]
    log = (folder / "console.log").read_text().splitlines()
    resets, plans, rejects = [], [], []
    for n, line in enumerate(log, 1):
        match = re.search(r"Executing online reset -> epoch=(\d+), boundary=([.\d]+)", line)
        if match:
            resets.append((float(match[2]), int(match[1])))
        match = re.search(r"start_world=\(([^)]+)\)", line)
        if match:
            plans.append(dict(line=n, xy=list(map(float, match[1].split(",")))))
        if "Trajectory validation failed! Rejecting." in line:
            rejects.append(n)
    with (folder / "gicp-results.csv").open() as stream:
        results = [dict(t=float(r["ros_time"]), epoch=int(r["epoch"]), status=r["status"],
                        accepted=r["accepted"] == "1", stage=r["stage"],
                        solver_map_odom=[float(r[k]) for k in ("tx", "ty", "yaw")])
                   for r in csv.DictReader(stream)]
    path = folder / "localization.json"
    fixes = json.loads(path.read_text()) if path.exists() else []
    frames = aligned(obs, fixes, results, slopes, resets)
    report = analyze(frames, times["exit"], end)
    if not metadata.exists() or times["terminal"] is None or "recording" in score["missing"]:
        report["complete"] = False
        if report["verdict"] == "clear":
            report["verdict"] = "insufficient"
    return dict(run=str(folder), tunnel=tunnel, direction=direction, start_s=start,
                action=obs["status"], frames=frames, resets=resets, gicp=results,
                missing_tf_samples=sum("t" not in f for f in fixes) if fixes else None,
                planner_starts=plans, rejection_lines=rejects, **report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    print(json.dumps(replay(parser.parse_args().recording), allow_nan=False))

"""Single RMUC passage. Offline scoring reads only the recording and geometry."""
import csv
import json
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
WORLD = Path("assets/worlds/rmuc-2026")
TERMINAL = {"succeeded", "failed", "error", "rejected", "canceled", "unavailable"}


def sections(world, tunnel, direction):
    bounds = yaml.safe_load(world.read_text())["autonomous_tunnel"][tunnel]
    axis = bounds.get("axis", "x")
    low, high, left, right = ("west", "east", "south", "north")
    if axis == "y":
        low, high, left, right = left, right, low, high
    if direction < 0:
        low, high = high, low
    lines = dict(approach=bounds[low + "_entry"] - direction * .4,
                 entry=bounds[low + "_clear"], exit=bounds[high + "_clear"],
                 clear=bounds[high + "_clear"] + direction * .35)
    return axis, bounds[left], bounds[right], lines


def samples(path, axis, direction):
    across = "y" if axis == "x" else "x"
    with path.open() as stream:
        for row in csv.DictReader(stream):
            vx, vy = (float(row[f"meas_v{a}_world_mps"]) for a in "xy")
            yield (float(row["t_s"]), float(row[f"chassis_{axis}_m"]),
                   float(row[f"chassis_{across}_m"]), math.hypot(vx, vy),
                   direction * (vx if axis == "x" else vy))


# The native CSV recorder decimates the 1 ms physics clock to 5 ms.
CSV_PERIOD = .005


def measure(trajectory, start, stop, direction, low, high, lines):
    times = dict.fromkeys(lines)
    speeds, gaps, slow, discarded = {}, [], [], []
    previous = None
    interrupted = False
    for sample in trajectory:
        t, u, lateral, _, along = sample
        if not all(map(math.isfinite, sample)):
            raise ValueError("non-finite trajectory")
        if previous and t < previous[0]:
            raise ValueError("recording crosses a reset")
        if start is None or t < start or t > stop:
            continue
        if previous is None:
            if t - start > CSV_PERIOD + 1e-9:
                gaps.append([start, t])
            previous = sample
            continue
        pt, pu, cross, pv, _ = previous
        previous = sample
        if interrupted or times["clear"] is not None:
            continue
        gap = t - pt > CSV_PERIOD + 1e-9
        if gap:
            gaps.append([pt, t])
        outside = not (low <= lateral <= high and low <= cross <= high)
        retreat = any(times[name] is not None and direction * (u - lines[name]) < 0
                      for name in ("approach", "entry"))
        if gap or outside or retreat:
            if times["exit"] is None:
                if any(v is not None for v in times.values()):
                    discarded.append(dict(at=t, lines=times))
                times, speeds, slow = dict.fromkeys(lines), {}, []
            else:
                # The exit is still proven. The longer interval is no longer continuous.
                interrupted = True
            continue
        if times["approach"] is not None and pv < .1 and t > pt:
            if slow and slow[-1][1] == pt:
                slow[-1][1] = t
            else:
                slow.append([pt, t])
        for name, line in lines.items():
            if name == "exit" and times["entry"] is None:
                continue
            if name == "clear" and times["exit"] is None:
                continue
            if times[name] is None and direction * (pu - line) < 0 <= direction * (u - line):
                times[name] = t
                speeds[name] = along
    if previous and times["clear"] is None and stop - previous[0] > CSV_PERIOD + 1e-9:
        gaps.append([previous[0], stop])
    complete = times["approach"] is not None and times["clear"] is not None
    return dict(lines=times, axial_mps=speeds, gaps_s=gaps, slow_intervals_s=slow,
                slow_s=round(sum(b-a for a, b in slow), 9) if complete else None,
                discarded=discarded, last=previous[0] if previous else None)


def score_run(folder, tunnel, direction, goal, limit):
    manifest = folder / "case.json"
    if manifest.exists():
        case = json.loads(manifest.read_text())
        expected = dict(tunnel=tunnel, direction=direction, goal=list(goal), limit=limit)
        if any(case[k] != value for k, value in expected.items()):
            raise ValueError("replay arguments differ from case.json")
    world = folder / "world.yaml"
    axis, low, high, lines = sections(world if manifest.exists() or world.exists() else ROOT / WORLD / "world.yaml",
                                      tunnel, direction)
    obs = json.loads((folder / "obs.json").read_text())
    start = next(iter(obs["start"]), None)
    status = obs["status"]
    terminal = next(((t, state) for t, state in obs["states"]
                     if start is not None and t is not None and start <= t <= limit
                     and state in TERMINAL), (None, None))
    end, state = terminal
    reported = status.get("goal") or {}
    missing = []
    if (len(obs["start"]) != 1 or any(s == "replacing" for _, s in obs["states"])
            or (end is not None and state != status.get("state"))
            or any(reported.get(k) != v for k, v in zip(("x", "y", "yaw"), [*goal, 0.]))):
        missing.append("original_goal")
        state = None
        end = None
    stop = end if end is not None else limit
    times = dict(sent=start, fold=None, ready=None, approach=None, entry=None,
                 exit=None, clear=None, unfold=None, terminal=end)
    for t, target, ready in obs.get("posture", []):
        if start is None or t < start or t > stop:
            continue
        if target == "folded":
            if times["fold"] is None:
                times["fold"] = t
            if ready and times["ready"] is None:
                times["ready"] = t
        elif target == "normal" and times["fold"] is not None and times["unfold"] is None:
            times["unfold"] = t

    trajectory = samples(folder / "simulation.csv", axis, direction)
    track = measure(trajectory, start, stop, direction, low, high, lines)
    times.update(track.pop("lines"))
    last = track.pop("last")
    if not missing and not state and last is not None and last >= limit - .001 and status.get("state") not in TERMINAL:
        state = "timeout"
        times["terminal"] = limit
    crossed = times["exit"] is not None
    passage = times["exit"] - times["approach"] if crossed and times["approach"] is not None else None
    if not state:
        missing.append("terminal")
    if obs.get("returncode", 0) != 0:
        missing.append("recording")
    if track["gaps_s"] or last is None:
        missing.append("trajectory")
    if missing:
        outcome = "insufficient"
    elif state != "succeeded" or not crossed:
        outcome = "failed"
    else:
        outcome = "success"
    missing.extend(name for name, t in times.items() if t is None and name not in missing)
    if outcome == "success" and missing:
        outcome = "insufficient"
    continuity = track["slow_s"] <= .1 if track["slow_s"] is not None else None
    return dict(outcome=outcome, missing=missing, state=state, crossed=crossed, continuity_ok=continuity,
                times_s=times, passage_s=passage, **track,
                task_s=end-start if state == "succeeded" else None)


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tunnel", choices=("home_left", "lower_left", "lower_right", "upper_right"))
    parser.add_argument("direction", type=int, choices=(-1, 1))
    parser.add_argument("--goal", type=float, nargs=2, required=True, metavar=("X", "Y"))
    parser.add_argument("--limit", type=float, default=34., help="simulation end time in seconds")
    parser.add_argument("--spawn", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW"))
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--contacts", action="store_true", help="record per-step contact trace alongside CSV")
    args = parser.parse_args()
    if bool(args.replay) == bool(args.spawn) or (args.replay and args.contacts):
        parser.error("provide --spawn [--contacts] or --replay")
    if args.limit <= 0 or not all(map(math.isfinite, [args.limit, *args.goal, *(args.spawn or [])])):
        parser.error("expected finite values and a positive time limit")
    folder = args.replay
    try:
        if not folder:
            from tunnel_record import record
            folder = record(args, ROOT, WORLD)
        result = score_run(folder, args.tunnel, args.direction, args.goal, args.limit)
    except (OSError, KeyError, ValueError, RuntimeError, ImportError) as error:
        result = dict(outcome="insufficient", error=str(error))
    report = json.dumps(result, indent=2, allow_nan=False)
    if folder and not args.replay:
        with (folder / "score.json").open("x") as output:
            output.write(report + "\n")
    print(report)
    return {"success": 0, "failed": 1, "insufficient": 2}[result["outcome"]]


if __name__ == "__main__":
    raise SystemExit(main())

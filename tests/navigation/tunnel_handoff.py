"""Analyze observed ROS handoff, safety-line entry and the native motion trace."""
import csv
import json
import math
from pathlib import Path
import sys

from tunnel_run import samples, score_run, sections
from tunnel_summary import entries, read


def extend(spans, start, end):
    if start >= end:
        return
    if spans and spans[-1][1] == start:
        spans[-1][1] = end
    else:
        spans.append([start, end])


def intervals(commands, stop):
    zero, expired = [], []
    gaps = []
    for row, following in zip(commands, commands[1:] + [[stop]]):
        t, *values = row
        end = following[0]
        deadline = t + .25
        gaps.append(end - t)
        if not any(values):
            extend(zero, t, min(end, deadline))
        extend(expired, deadline, end)
    return dict(zero_requests_s=zero, silence_after_deadline_s=expired,
                max_gap_s=max(gaps, default=None))


def analyze(path):
    case, obs = read(path / "case.json"), read(path / "obs.json")
    name, sign = case["tunnel"], case["direction"]
    score = score_run(path, name, sign, case["goal"], case["limit"])
    times = score["times_s"]
    start, stop = times["sent"], times["terminal"] or case["limit"]
    if start is None:
        return dict(run=path.name, task=score, missing="no goal")
    axis, lo, hi, lines = sections(path / "world.yaml", name, sign)
    rows = list(samples(path / "simulation.csv", axis, sign))
    run = [r for r in rows if start <= r[0] <= stop]
    data = read(path / "handoff.json")
    streams = data["velocities"]

    def commands(topic):
        return [[t, *v] for t, source, *v in streams if start <= t <= stop and source == topic]

    passage = commands("/sentry/gimbal/passage_cmd_vel")
    executor = commands("/cmd_vel_mpc")
    chassis = commands("/sim/cmd_vel")
    capture = passage[0][0] if passage else None
    transitions = {}
    for t, actions in data["actions"]:
        if start <= t <= stop:
            for uid, code in actions:
                transitions.setdefault(uid, {}).setdefault(code, t)
    # A failed route may have canceled other children before this handoff.
    cancel = next((e for e in transitions.values() if 3 in e and capture is not None
                   and e[3] >= capture - .005), {})
    unfold = times["unfold"]
    resumed = next((a[2] for a in transitions.values() if 2 in a and times["exit"] is not None
                    and a[2] >= times["exit"]), None)
    normal = next((t for t, target, ok in obs["posture"]
                   if unfold and t >= unfold and target == "normal" and ok), None)

    def first_motion(series, after):
        return next((v for v in series if after is not None and v[0] >= after and any(v[1:])), None)

    with (path / "simulation.csv").open() as stream:
        native = [[float(r["t_s"]), float(r["cmd_vx_world_mps"]), float(r["cmd_vy_world_mps"])]
                  for r in csv.DictReader(stream) if start <= float(r["t_s"]) <= stop]
    new_chassis = first_motion(chassis, resumed)
    handoff = dict(capture_observed_s=capture, first_passage=passage[0] if passage else None,
                   canceling_s=cancel.get(3), canceled_s=cancel.get(5), executor_states=transitions,
                   last_executor_before_cancel=next((v for v in reversed(executor)
                                                     if 5 in cancel and v[0] <= cancel[5]), None),
                   first_chassis_after_capture=first_motion(chassis, capture),
                   first_native_after_capture=first_motion(native, capture),
                   resumed_s=resumed, normal_ready_s=normal,
                   new_executor=first_motion(executor, resumed), new_chassis=new_chassis,
                   next_nonzero_native_sample=first_motion(native, new_chassis[0] if new_chassis else None),
                   **intervals(chassis, stop))
    center = {"home_left": 13.41, "lower_right": 1.48, "upper_right": 19.25, "lower_left": 9.90}[name]

    def position(t):
        point = next((r for r in rows if t is not None and r[0] >= t), None)
        if point:
            stamp, u, v, speed, along = point
            return dict(t=stamp, along=u, lateral_error_m=v-center,
                        remaining_m=sign*(lines["entry"]-u), speed=speed, axial_speed=along)

    waiting = [r for r in run if times["ready"] is None or r[0] < times["ready"]]
    crossing = entries(run, obs["posture"], sign, lines["entry"], lo, hi)
    stopped = []
    for a, b in zip(run, run[1:]):
        if a[3] < .1 and b[0] - a[0] <= .005000001:
            extend(stopped, a[0], b[0])
    return dict(run=path.name, task=score, spawn=position(0), at_capture=position(capture),
                at_ready=position(times["ready"]), entries=crossing,
                min_pre_ready_m=min((sign*(lines["entry"]-r[1]) for r in waiting), default=None),
                slow_task_s=stopped, handoff=handoff)


if __name__ == "__main__":
    results = []
    for arg in sys.argv[1:]:
        folder = Path(arg)
        if folder.is_file():
            folder = Path(folder.read_text().splitlines()[0])
        try:
            results.append(analyze(folder))
        except (OSError, KeyError, ValueError) as exc:
            results.append(dict(run=folder.name, missing=str(exc)))
    print(json.dumps(results, indent=2, allow_nan=False))

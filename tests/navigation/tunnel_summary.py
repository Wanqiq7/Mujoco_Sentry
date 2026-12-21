"""Offline verdicts. A provisional localization screen never certifies a run."""
from bisect import bisect_right
import json
from pathlib import Path
import shlex

from tunnel_contacts import PORTALS, report
from tunnel_localization import replay
from tunnel_run import CSV_PERIOD, measure, samples, score_run, sections


def entries(trace, posture, direction, line, low, high):
    events = []
    for before, after in zip(trace, trace[1:]):
        t, along, across = after[:3]
        if not (low <= across <= high and low <= before[2] <= high
                and direction * (before[1] - line) < 0 <= direction * (along - line)):
            continue
        i = bisect_right(posture, t + 1e-9, key=lambda row: row[0])
        feedback = posture[i - 1] if i else None
        ready = None
        if (feedback and t - feedback[0] <= CSV_PERIOD + 1e-9
                and 0 < t - before[0] <= CSV_PERIOD + 1e-9):
            ready = feedback[1] == "folded" and feedback[2] is True
        events.append(dict(t=t, ready=ready, feedback=feedback))
    return events


def read(path):
    return json.loads(path.read_text())


def summarize(folder):
    runs = []
    for index, job in enumerate(read(folder / "plan.json")):
        code = folder / f"{index}.exit"
        row = dict(index=index, tunnel=job["tunnel"], direction=job["direction"],
                   retry=shlex.join(job["command"]), passed=False,
                   exit_code=None)
        runs.append(row)
        try:
            if code.exists():
                row["exit_code"] = int(code.read_text())
            path = Path((folder / f"{index}.log").read_text().splitlines()[0])
            row["evidence"] = str(path)
            row.update(evaluate(path, job))
            row["failures"] = failures(row)
            row["passed"] = not row["failures"]
        except (OSError, IndexError, KeyError, TypeError, ValueError) as exc:
            row["incomplete"] = str(exc)
    return dict(batch=str(folder), runs=runs, passed=bool(runs) and all(r["passed"] for r in runs))


def other_routes(path, start, stop, name, direction):
    routes = []
    for axis in ("x", "y"):
        trace = list(samples(path / "simulation.csv", axis, 1))
        for tunnel in PORTALS:
            for sign in (-1, 1):
                coordinate, lo, hi, lines = sections(path / "world.yaml", tunnel, sign)
                if coordinate != axis or (name, direction) == (tunnel, sign):
                    continue
                track = measure(trace, start, stop, sign, lo, hi, lines)
                if track["lines"]["exit"] is not None:
                    routes.append([tunnel, sign])
    return routes


def route_result(score, other):
    if score["crossed"]:
        return "crossed" if score["state"] == "succeeded" else "exit_only"
    if other:
        return "wrong_route"
    if score["outcome"] == "insufficient":
        return "unobserved"
    return "bypass" if score["state"] == "succeeded" else "incomplete"


def evaluate(path, job):
    name, sign = job["tunnel"], job["direction"]
    case = read(path / "case.json")
    if case["spawn"] != list(job["spawn"]):
        raise ValueError("unexpected spawn arguments")
    score = score_run(path, name, sign, job["goal"], job["limit"])
    times = score["times_s"]
    axis, lo, hi, lines = sections(path / "world.yaml", name, sign)
    obs = read(path / "obs.json")
    trace = list(samples(path / "simulation.csv", axis, sign))
    i = "xy".index(axis)
    spawn = obs["pos"][0]
    valid = (0 <= spawn[0] <= CSV_PERIOD and sign * (spawn[1+i] - lines["approach"]) < 0
             and sign * (job["goal"][i] - lines["clear"]) > 0
             and all(lo <= xy[1-i] <= hi for xy in (spawn[1:3], job["goal"])))
    end = times["terminal"] or job["limit"]
    start = times["sent"]
    crossings = entries([r for r in trace if r[0] <= end], obs["posture"], sign,
                        lines["entry"], lo, hi)
    other = other_routes(path, start, end, name, sign) if not score["crossed"] else []
    row = dict(actual_spawn=spawn, bounds_valid=valid, route=route_result(score, other),
               other_routes=other, entries=crossings, task=score,
               external_unchanged=read(path / "audit-result.json")["unchanged"])
    try:
        trace_path, = path.glob("contacts-*.tsv")
        contact, = report(trace_path, None)["rounds"]
        covered = contact["complete"] and contact["expected_steps"] == round(job["limit"] * 1000)
        counts = contact["observed_steps_by_surface"]
        row["contacts"] = dict(scope="all_portals", complete=covered, steps=contact["sampled_steps"],
                               roof_events=contact["roof_events"] if covered else None,
                               roof_steps=contact["roof_steps"] if covered else None,
                               side_steps=counts.get("side", 0) if covered else None,
                               unknown_steps=counts.get("unknown", 0) if covered else None)
    except (ValueError, OSError, KeyError, IndexError) as exc:
        row["contacts"] = dict(complete=False, error=str(exc))
    row["localization"] = dict(verified=False, criterion="03-provisional-v1")
    try:
        location = replay(path)
        row["localization"].update({k: location[k] for k in (
            "exit_s", "end_s", "complete", "thresholds", "gaps_s", "jumps")})
        row["localization"]["screen"] = location["verdict"]
        if not location["jumps"]:
            row["localization"]["jumps"] = None  # No certified zero under provisional criteria.
    except (ValueError, OSError, KeyError, IndexError) as exc:
        row["localization"]["error"] = str(exc)
    return row


def failures(row):
    contact = row["contacts"]
    localization = row["localization"]
    checks = {
        "task": row["exit_code"] == 0 and row["task"]["outcome"] == "success",
        "route": row["bounds_valid"] and row["route"] == "crossed",
        "readiness": bool(row["entries"]) and all(e["ready"] is True for e in row["entries"]),
        "continuity": row["task"]["continuity_ok"] is True,
        "contact_coverage": contact["complete"],
        "localization": localization["verified"] and localization.get("screen") == "clear",
        "external_audit": row["external_unchanged"],
    }
    if contact["complete"]:
        checks["roof"] = contact["roof_events"] == 0
    return [label for label, ok in checks.items() if not ok]

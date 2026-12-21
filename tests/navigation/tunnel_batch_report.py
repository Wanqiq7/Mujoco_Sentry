"""Reconstruct the fixed denominator from the plan, including unfinished slots."""
from collections import Counter, defaultdict
import fcntl
import math

from tunnel_batch import RULES, command, digest, pending, read, validate_case
from tunnel_contacts import PORTALS
from tunnel_run import samples, sections
from tunnel_summary import entries, evaluate


def breakdown(rows):
    return dict(total=len(rows), tasks=sum(r["success"] for r in rows),
                terminal=dict(Counter(r["status"] for r in rows)),
                stage=dict(Counter(r["stage"] for r in rows)),
                route=dict(Counter(r["route"] for r in rows)),
                unverified=sum(bool(r["missing"]) for r in rows))


def totals(rows):
    if [r["id"] for r in rows] != [f"{i:03}" for i in range(1, RULES["total"]+1)]:
        raise ValueError("incomplete or duplicate report rows")
    directions, portals, violations, missing = (defaultdict(list) for _ in range(4))
    for row in rows:
        directions[f'{row["tunnel"]} {row["direction"]:+}'].append(row)
        portals[row["tunnel"]].append(row)
        for label in row["events"]:
            violations[label].append(row["id"])
        for label in row["missing"]:
            missing[label].append(row["id"])
    failures = [r["id"] for r in rows if not r["success"]]
    definitive = [r for r in rows if not r["success"] and r["status"] in
                  ("failed", "canceled", "rejected", "error", "timeout", "unavailable", "bypass")]
    if violations or len(definitive) > RULES["total"] - RULES["minimum_tasks"]:
        verdict = "fail"
    elif missing or len(rows)-len(failures) < RULES["minimum_tasks"]:
        verdict = "insufficient"
    else:
        verdict = "pass"
    worst = {}
    for key in ("slow_s", "roof_steps", "task_s", "passage_s", "initial_error_m", "jump_m"):
        values = [(r[key], r["id"]) for r in rows if r.get(key) is not None]
        if values:
            value, case_id = max(values)
            worst[key] = dict(id=case_id, value=value)
    return dict(verdict=verdict, **breakdown(rows), violations=dict(violations),
                missing_evidence=dict(missing), failed_or_unverified_tasks=failures, worst=worst,
                by_direction={k: breakdown(v) for k, v in directions.items()},
                by_portal={k: breakdown(v) for k, v in portals.items()})


def report(root, manifest):
    pending(root, manifest["jobs"])
    rows = []
    unfinished = "interrupted"
    with (root / "manifest.json").open() as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError:
            unfinished = "in_progress"
    signature = digest(root / "manifest.json")
    for job in manifest["jobs"]:
        slot = root / job["id"]
        data = slot / f'{root.name}-{job["id"]}'
        row = dict(id=job["id"], tunnel=job["tunnel"], direction=job["direction"],
                   evidence=str(data), events=[], missing=[], success=False, route="unobserved")
        rows.append(row)
        if not (slot / "finish.json").is_file():
            status = unfinished if slot.exists() else "not_run"
            row.update(status=status, stage=status, missing=[status])
            continue
        try:
            start, end = read(slot / "start.json"), read(slot / "finish.json")
            if (start["manifest"] != signature or start["id"] != job["id"]
                    or start["command"] != command(job) or not end["stable"] or data.is_symlink()):
                raise ValueError("wrong attempt or unstable runtime")
            if end["files"] != {p.name: digest(p) for p in data.iterdir() if p.is_file()}:
                raise ValueError("changed recording")
            case = read(data / "case.json")
            validate_case(case, job, data.name)
            row["exit_code"] = end["code"]
            row["dependency_snapshot"] = end["files"]["navigation-before.json"]
            row.update(evaluate(data, job))
            assess(row, data, job)
        except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError) as exc:
            row.update(success=False, status="unverified", stage="recording",
                       missing=["recording"], error=str(exc))
    for key in ("epoch", "dependency_snapshot"):
        groups = Counter(r[key] for r in rows if r.get(key))
        for r in rows:
            if r.get(key) and (groups[r[key]] > 1 if key == "epoch" else len(groups) > 1):
                r["missing"].append(key)
                r["success"] = False
    return dict(batch=root.name, manifest=signature, rules=manifest["rules"], **totals(rows), runs=rows)


def all_entries(trace, posture, world):
    hits = []
    for name, portal in PORTALS.items():
        track = trace if not portal.axis else [(t, y, x) for t, x, y, *_ in trace]
        for sign in (-1, 1):
            _, low, high, lines = sections(world, name, sign)
            for event in entries(track, posture, sign, lines["entry"], low, high):
                hits.append(dict(event, tunnel=name, direction=sign))
    return sorted(hits, key=lambda e: e["t"])


def assess(row, data, job):
    from tunnel_localization import replay
    from tunnel_recheck import first_fix
    events, missing = row["events"], row["missing"]
    task, contacts, loc = row["task"], row["contacts"], row["localization"]
    times = task["times_s"]
    row.update(slow_s=task["slow_s"], passage_s=task["passage_s"], task_s=task["task_s"],
               roof_steps=contacts.get("roof_steps"))
    trace = list(samples(data / "simulation.csv", "x", 1))
    if (not trace or trace[0][0] > .005000001 or trace[-1][0] < job["limit"]-.005000001
            or any(not 0 < b[0]-a[0] <= .005000001 for a,b in zip(trace, trace[1:]))):
        missing.append("trajectory")
    if not row["external_unchanged"]:
        missing.append("external_changes")
    if not row["bounds_valid"]:
        missing.append("spawn")
    if not contacts["complete"]:
        missing.append("contacts")
    elif contacts["roof_events"]:
        events.append("roof")
    feedback = read(data / "handoff.json")["feedback"]
    epochs = {m.get("sim_epoch") for m in feedback}
    posture = [[m["sim_time_s"], m["target"], m["ready"] is True and not m.get("fault")]
               for m in feedback]
    if (len(epochs) != 1 or not all(epochs)
            or any(b[0] < a[0] for a,b in zip(posture, posture[1:]))):
        missing.append("feedback")
    else:
        row["epoch"] = epochs.pop()
        hits = row["all_entries"] = all_entries(trace, posture, data / "world.yaml")
        if any(e["ready"] is False for e in hits):
            events.append("unready_entry")
        if any(e["ready"] is None for e in hits) or (task["crossed"] and not row["entries"]):
            missing.append("entry")
    if task["slow_s"] is None or task["gaps_s"]:
        missing.append("continuity")
    elif task["slow_s"] > RULES["slow_limit_s"]:
        events.append("low_speed")

    loc["criterion"] = RULES["localization"]["version"]
    criterion = RULES["localization"]
    thresholds = dict(max_dt_s=criterion["gap_s"], max_age_s=criterion["gap_s"],
                      xy_m=criterion["xy_m"], yaw_rad=math.radians(criterion["yaw_deg"]))
    if not loc.get("complete") or loc.get("thresholds") != thresholds:
        missing.append("localization")
    else:
        loc["verified"] = True
        loc["jumps"] = loc["jumps"] or []
    if loc.get("jumps"):
        events.append("jump")
        row["jump_m"] = max(event["xy_m"] for event in loc["jumps"])
    # Keep the cold-start diagnostic separate from the post-exit jump window.
    if "error" not in loc:
        replayed = replay(data)
        first = first_fix(replayed["frames"], replayed["gicp"])
        fix = first["first_normal"]
        row["initial_error_m"] = fix["error_m"] if fix else None
        loc.update(first_normal=fix, first_trusted=first["first_trusted"],
                   offset_at_exit=replayed["offset_at_exit"], recovered_s=replayed["recovered_s"])

    state = task["state"]
    if times["sent"] is None and contacts["complete"] and "trajectory" not in missing:
        state = "timeout"
        stage = "before_goal"
    elif row["route"] in ("bypass", "wrong_route"):
        stage = row["route"]
        if state == "succeeded":
            state = "bypass"
    elif task["outcome"] == "success" and row["exit_code"] == 0 and row["bounds_valid"]:
        stage = "success"
        row["success"] = True
    elif times["exit"] is not None:
        stage = "after_exit"
    elif times["entry"] is not None:
        stage = "passage"
    else:
        stage = "approach"
    if task["outcome"] == "insufficient":
        missing.append("task")
    row.update(status=state or "unverified", stage=stage)

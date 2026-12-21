"""Score public operator inputs against firmware control, measured motion and actions."""
import csv
import json
from pathlib import Path
import sys

from tunnel_run import ROOT, WORLD, measure, samples, sections
from tunnel_summary import entries


def evaluate(phase, events, controls, trajectory=()):
    def first(name):
        return next((e for e in events if e["event"] == name), {})

    def stamp(name):
        return first(name).get("t", float("inf"))

    manual, auto = stamp("manual"), stamp("auto")
    manual_sample = next((float(s["t_s"]) for s in controls
                          if manual <= float(s["t_s"]) < auto
                          and s["source"] == "manual" and int(s["online"])), None)
    resumed = next((float(s["t_s"]) for s in controls
                    if float(s["t_s"]) > auto
                    and s["source"] == "navigation" and abs(float(s["vy"])) + abs(float(s["vx"])) > 0), None)
    commands = [e for e in events if e["event"] == "velocity" and any(e["v"])]
    previous = next((e for e in reversed(commands) if e["t"] < manual), None)
    deliveries = [e for e in events if e["event"] == "child"]
    checks = {"single_executor": bool(deliveries) and not first("overlap")}
    unverified = ["physical gamepad", "window manager", "real localization/MPC"]
    passage = None
    if phase in ("inside", "exit", "approach"):
        point = first("manual").get("x")
        bounds = {"approach": (0, 12.85), "inside": (12.85, 16.4), "exit": (16.4, 17.1)}
        low, high = bounds[phase]
        current = next((e for e in reversed(events) if e["event"] == "posture" and e["t"] <= manual), {})
        checks.update(
            correct_stage=point is not None and low <= point < high and
            current.get("target") == ("normal" if phase == "exit" else "folded")
            and current.get("ready") == (phase == "inside"),
            manual_selected=manual_sample is not None,
            stick_selected=any(stamp("stick") < float(s["t_s"]) < stamp("center") and
                               s["source"] == "manual" and abs(float(s["vy"])) > .1 for s in controls),
            navigation_resumed=resumed is not None and manual < stamp("center") < auto,
            no_late_motion=manual_sample is not None and previous is not None and not any(
                manual_sample <= float(s["t_s"]) < auto and s["source"] == "navigation"
                for s in controls),
            same_goal=any(e["t"] > auto and e["target"] == 17.1 for e in deliveries)
            and sum(e["event"] == "goal" for e in events) == 1,
        )
    if phase == "cancel":
        after = first("after_cancel")
        checks.update(
            remained_canceled=after.get("state") == "canceled" and after.get("pending") == 0
            and not any(e["t"] > auto for e in commands + deliveries),
            focus_preserved_authority=first("unfocused").get("authorized") is True,
            detached=any(stamp("disconnect") <= e["t"] <= stamp("reconnect") and not e["value"]
                         for e in events if e["event"] == "authority"),
            paused=bool(first("paused")) and stamp("paused") == stamp("still_paused"),
            authority_preserved_on_resume=first("resume").get("authorized") is True
            and first("resume").get("state") == "canceled",
        )
    elif phase == "replace":
        checks.update(replaced=[e["target"] for e in deliveries] == [12.25, 11.7],
                      stopped_before_replacement=len(deliveries) == 2 and
                      stamp("cancel_request") < stamp("cancel_result") <= deliveries[-1]["t"])
    elif phase == "reset":
        checks.update(reset=bool(first("reset_complete")) and bool(commands))
    elif phase == "fresh":
        epoch = first("new_epoch")
        checks.update(
            idle=epoch.get("state") == "idle" and epoch.get("target") == "normal"
            and epoch.get("authorized") is False,
            no_old_motion=bool(controls) and not any(
                float(s["t_s"]) < stamp("goal") and s["source"] == "navigation"
                and abs(float(s["vy"])) + abs(float(s["vx"])) > 0 for s in controls),
            new_goal=[e["target"] for e in deliveries] == [11.7])
    else:
        _, low, high, lines = sections(ROOT / WORLD / "world.yaml", "home_left", 1)
        start = first("goal").get("t")
        stop = first("cancel").get("t", events[-1]["t"] if events else 0.)
        trace = [r for r in trajectory if start is not None and start <= r[0] <= stop]
        passage = measure(trace, start, stop, 1, low, high, lines)
        exit_time = passage["lines"]["exit"]
        posture = [(e["stamp"], e["target"], e["ready"] and not e.get("fault"))
                   for e in events if e["event"] == "posture"]
        crossings = entries(trace, posture, 1, lines["entry"], low, high)
        passage["entries"] = crossings
        checks.update(
            folded_at_entry=bool(crossings) and all(e["ready"] is True for e in crossings),
            no_early_unfold=exit_time is not None and bool(first("unfold"))
            and not any(e["event"] == "unfold" and 12.85 <= e["x"] < 16.4 for e in events),
            goal_handed_back=exit_time is not None and any(e["target"] == 17.1 and e["t"] >= exit_time
                                                            for e in deliveries))
        if phase in ("managed", "direct"):
            ready = next((e["stamp"] for e in events if e["event"] == "posture"
                          and e["target"] == "folded" and e["ready"]), None)
            checks["pre_fold_motion"] = any(
                stamp("fold") <= e["t"] < (ready if ready is not None else float("inf")) and e["x"] < 12.85 and e["speed"] > .1
                for e in commands)
            checks["continuous"] = (not passage["gaps_s"] and passage["slow_s"] is not None
                                    and passage["slow_s"] <= .1)
    if phase not in ("reset", "cancel"):
        checks["canceled"] = bool(first("finished"))
    if phase in ("reset", "fresh"):
        unverified.append("late delivery of old readiness or action results across process restarts")
    if phase in ("approach", "inside", "exit") and not checks["manual_selected"]:
        unverified.append("manual takeover at requested stage")
    gaps = [b["t"] - a["t"] for a, b in zip(commands, commands[1:])]
    handback = next((e["t"] for e in deliveries if e["target"] == 17.1), None)
    first_new = next((e for e in commands if handback is not None and e["t"] > handback), None)
    failure = first("failure")
    return dict(phase=phase, preselected_folded=bool(first("select_folded")), manual_s=manual_sample, resumed_s=resumed, checks=checks,
                passed=all(checks.values()) and not failure, child_goals=deliveries, failure=failure,
                last_motion=previous, passage=passage, unverified=unverified,
                manual_input=first("manual"), reauthorize=first("auto"),
                max_nonzero_gap_s=max(gaps, default=None), first_nonzero_after_handback=first_new)


def report(folder):
    controls = folder / "controls.csv"
    rows = []
    if controls.exists():
        with controls.open() as file:
            rows = list(csv.DictReader(file))
    events = json.loads((folder / "events.json").read_text())
    csv_path = folder / "simulation.csv"
    result = evaluate(folder.name, events, rows, samples(csv_path, "x", 1) if csv_path.exists() else ())
    return result


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        print(json.dumps(report(Path(arg)), allow_nan=False))

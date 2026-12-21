"""Score a complete map goal independently of any individual passage's approach line."""

import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tunnel_contacts import report
from tunnel_run import TERMINAL


def measure(folder):
    case = json.loads((folder / "case.json").read_text())
    obs = json.loads((folder / "obs.json").read_text())
    params = yaml.safe_load((folder / "navigation.yaml").read_text())["nav_executor"]["ros__parameters"]
    logs = (folder / "console.log").read_text()
    state = obs["status"]
    goal = state.get("goal") or {}
    if (
        len(obs["start"]) != 1
        or [goal.get("x"), goal.get("y")] != case["goal"]
        or obs["returncode"]
        or any(s == "replacing" for _, s in obs["states"])
    ):
        raise ValueError(f"{folder}: invalid goal or recording")
    (start,) = obs["start"]
    end, result = next(
        ((t, s) for t, s in obs["states"] if t is not None and t >= start and s in TERMINAL),
        (case["limit"], "timeout"),
    )
    if result != "timeout" and result != state["state"]:
        raise ValueError(f"{folder}: inconsistent terminal status")
    with (folder / "simulation.csv").open() as stream:
        points = [
            (float(r["t_s"]), float(r["chassis_x_m"]), float(r["chassis_y_m"]))
            for r in csv.DictReader(stream)
            if start <= float(r["t_s"]) <= end
        ]
    if (
        not points
        or points[0][0] - start > 0.00501
        or end - points[-1][0] > 0.00501
        or any(not 0 < b[0] - a[0] <= 0.00501 for a, b in zip(points, points[1:]))
    ):
        raise ValueError(f"{folder}: incomplete trajectory")
    length = sum(math.dist(a[1:], b[1:]) for a, b in zip(points, points[1:]))
    # Count true non-wheel contacts separately. "Unknown" also includes wheel contacts
    # on slopes, for which a wheel/flat-ground normal threshold is inappropriate.
    (trace,) = folder.glob("contacts-*.tsv")
    contacts = report(trace, None)
    (frame,) = contacts["rounds"]
    if not contacts["complete"] or frame["sampled_steps"] * 0.001 < end - 0.001:
        raise ValueError(f"{folder}: incomplete contacts")
    events = [
        e for e in frame["events"] if e["last_step"] >= start * 1000 and e["first_step"] < end * 1000
    ]
    body = {}
    with trace.open() as stream:
        names = {}
        for line in stream:
            if line.startswith("geom\t"):
                _, idx, name, *_ = line.split()
                names[idx] = name
            elif line.startswith("step\t"):
                step = int(line.split()[2])
                if step >= end * 1000:
                    break
            elif line.startswith("pair\t") and step >= start * 1000:
                p = line.split()
                geom = names.get(p[1], names.get(p[2]))
                if (
                    geom
                    and not geom.endswith("_Wheel_contact")
                    and int(p[9]) == 0
                    and int(p[10]) >= 0
                    and float(p[11]) <= 0
                ):
                    body.setdefault(step, []).append((geom, *map(float, p[11:15])))
    route = re.findall(r"Cleared tunnel (\w+);", logs)
    model = params["planner"]["smac_2d"].get("route_model", "legacy")
    output = dict(
        run=folder.name,
        seed=case["seed"],
        goal=case["goal"],
        scale=params["prior_map"]["cost_scaling_factor"],
        model=model,
        state=result,
        seconds=round(end - start, 3) if result == "succeeded" else None,
        metres=round(length, 3),
        final_error_m=round(math.dist(points[-1][1:], case["goal"]), 3),
        cleared=route,
        searches=logs.count("Static prior costmap global search input:"),
        roof_events=sum(e["surface"] == "roof" for e in events),
        side_events=sum(e["surface"] == "side" for e in events),
        body_contact_ms=len(body),
        body_depth_mm=round(
            -1000
            * min((c[1] for contacts_at_step in body.values() for c in contacts_at_step), default=0.0),
            3,
        ),
    )
    (folder / "route-report.json").write_text(
        json.dumps(
            dict(
                **output,
                body_contacts=body,
                portal_events=[e for e in events if e["surface"] in ("roof", "side")],
            ),
            indent=2,
        )
    )
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recordings", nargs="+", type=Path)
    for folder in parser.parse_args().recordings:
        print(json.dumps(measure(folder)), flush=True)

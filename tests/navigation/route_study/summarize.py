"""Export all attempted runs, including failed launches, from a single study directory."""

import csv
import json
from pathlib import Path
import re
from statistics import median
import sys

import yaml


def read(folder):
    report = json.loads((folder / "route-report.json").read_text())
    profile = yaml.safe_load((folder / "navigation.yaml").read_text())["nav_executor"][
        "ros__parameters"
    ]
    planner = profile["planner"]
    smac = planner["smac_2d"]
    nav_model = smac.get("route_model", "legacy")
    log = (folder / "console.log").read_text()
    manifest = folder / "variant.json"
    metadata = json.loads(manifest.read_text()) if manifest.exists() else {}
    run = folder / "run.json"
    experiment = json.loads(run.read_text()).get("rmuc_navigation") if run.exists() else None
    if experiment:
        if metadata or experiment["profile"] != "tunnel-time-v1" or "Route study: cell-centred ESDF" not in log:
            raise ValueError(f"inconsistent packaged experiment {folder}")
        metadata = dict(recheck_runtime=True, search_stamps=True, entry=True)
    variant = f"{nav_model}-{report['scale']}"
    if nav_model == "time":
        variant += f"-east-{smac['passages'][4]}s"
    if ("recheck_runtime" in metadata) != ("Bounded detour recheck enabled" in log):
        raise ValueError(f"inconsistent recheck runtime {folder}")
    if "recheck_runtime" in metadata:
        if metadata.get("search_stamps"):
            if "Route study: A* search stamps enabled" not in log:
                raise ValueError(f"search stamp support not loaded in {folder}")
            last = -1
            for submitted, search in re.findall(r"submitted_ns=(\d+) search_ns=(\d+)", log):
                if int(search) < int(submitted) or int(search) <= last:
                    raise ValueError(f"stale or repeated search in {folder}")
                last = int(search)
            if log.count("Recheck detour ") > 4 or (last == -1 and "Recheck detour " in log):
                raise ValueError(f"invalid recheck log in {folder}")
            variant += "-recheck"
        else:
            variant += "-unstamped"
    elif "prototype" in metadata:
        variant += "-" + metadata["prototype"]
    elif "Recheck detour " in log:
        raise ValueError(f"unidentified recheck experiment {folder}")
    if bool(metadata.get("entry")) != ("Entry damping enabled" in log):
        raise ValueError(f"inconsistent entry control in {folder}")
    if metadata.get("entry"):
        variant += "-entry"
    if "Route study: cell-centred ESDF" in log:
        variant += "-center"
    resolution = planner["rog_map"]["resolution"]
    if resolution != 0.05:
        variant += f"-map-{resolution}m"
    if (folder / "navigation-before.json").read_bytes() != (
        folder / "navigation-after.json"
    ).read_bytes():
        raise ValueError(f"installation changed during {folder}")
    if (
        report["model"] != nav_model
        or report["scale"] != profile["prior_map"]["cost_scaling_factor"]
    ):
        raise ValueError(f"inconsistent variant {folder}")
    if nav_model != "legacy" and f"route_model={nav_model}" not in log:
        raise ValueError(f"model not loaded in {folder}")
    if not (
        planner["minco_optimizer"]["collision_dist"] == 0.321
        and smac["use_esdf_cost"]
        and profile["prior_map"]["footprint_padding"] == 0.02
        and "inscribed=0.341m, inflation=0.800m" in log
    ):
        raise ValueError(f"inconsistent collision configuration {folder}")
    observation = json.loads((folder / "obs.json").read_text())
    (start,) = observation["start"]
    first = next(
        (
            t
            for t, x, y, *_ in observation["pos"]
            if t >= start and (x - 4.6) ** 2 + (y - 7.3) ** 2 > 0.05**2
        ),
        None,
    )
    report.pop("body_contacts")
    report.pop("portal_events")
    report["cleared"] = " -> ".join(report["cleared"])
    return dict(
        variant=variant,
        **report,
        rechecks=log.count("Recheck detour "),
        sent_s=start,
        startup_s=round(first - start, 3) if first else None,
        message=observation["status"].get("message", ""),
    )


def export(folder):
    rows = sorted(
        (read(p.parent) for p in folder.glob("*/route-report.json")),
        key=lambda r: (r["variant"], r["seed"], r["run"]),
    )
    if not rows:
        raise ValueError("no scored runs")
    if len({tuple(row["goal"]) for row in rows}) != 1:
        raise ValueError("compare one goal per study directory")
    with (folder / "results.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for variant in sorted(set(r["variant"] for r in rows)):
        group = [r for r in rows if r["variant"] == variant]
        completed = [r for r in group if r["state"] == "succeeded"]
        print(
            variant,
            f"{len(completed)}/{len(group)}",
            "median seconds",
            median(r["seconds"] for r in completed) if completed else None,
            "median metres",
            median(r["metres"] for r in completed) if completed else None,
            "side events",
            sum(r["side_events"] for r in group),
            "roof events",
            sum(r["roof_events"] for r in group),
            "body contact ms",
            [r["body_contact_ms"] for r in group],
        )


if __name__ == "__main__":
    export(Path(sys.argv[1]))

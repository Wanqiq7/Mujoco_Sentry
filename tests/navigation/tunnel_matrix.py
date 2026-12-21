"""Run a fixed bidirectional RMUC smoke matrix, or re-evaluate its raw evidence."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time

from isolation import require_local_domain
from tunnel_run import ROOT

HALF_PI = math.pi / 2
# Independent high-side spawns include drop clearance over the raised ramps.
CASES = {
    ("home_left", 1): ((11.25, 13.41, .08, HALF_PI), (17.1, 13.41)),
    ("home_left", -1): ((17.60, 13.41, .27, -HALF_PI), (11.25, 13.41)),
    ("lower_right", -1): ((17.95, 1.48, .08, -HALF_PI), (12., 1.48)),
    ("lower_right", 1): ((11.60, 1.48, .27, HALF_PI), (17.95, 1.48)),
    ("upper_right", 1): ((19.25, 9.9, .17, HALF_PI), (19.25, 14.05)),
    ("upper_right", -1): ((19.25, 14.6, .26, 0.), (19.25, 9.9)),
    ("lower_left", -1): ((9.9, 5.8, .18, 0.), (9.9, .8)),
    ("lower_left", 1): ((9.9, .35, .26, HALF_PI), (9.9, 5.8)),
}


def plan(routes):
    for name, direction in routes:
        spawn, goal = CASES[name, direction]
        yield dict(tunnel=name, direction=direction, spawn=spawn, goal=goal, limit=34,
                   command=[sys.executable, str(Path(__file__).with_name("tunnel_run.py").resolve()),
                            name, str(direction), "--spawn", *map(str, spawn), "--goal",
                            *map(str, goal), "--contacts", "--limit", "34"])


def run(routes):
    require_local_domain()
    folder = ROOT / "output" / f"matrix-{time.time_ns()}"
    folder.mkdir(parents=True)
    print(folder, flush=True)
    jobs = list(plan(routes))
    (folder / "plan.json").write_text(json.dumps(jobs, indent=2))
    for index, job in enumerate(jobs):
        print(index, job["tunnel"], job["direction"], flush=True)
        with (folder / f"{index}.log").open("x") as log:
            try:
                proc = subprocess.run(job["command"], stdout=log, cwd=ROOT)
                code = proc.returncode
            except OSError as error:
                print(error, file=log)
                code = 2
        (folder / f"{index}.exit").write_text(str(code))
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--case", nargs=2, metavar=("TUNNEL", "DIRECTION"))
    args = parser.parse_args()
    routes = list(CASES)
    if args.case:
        route = (args.case[0], int(args.case[1]))
        if route not in CASES or args.replay:
            parser.error("select one valid route to run")
        routes = [route]
    folder = args.replay or run(routes)
    from tunnel_summary import summarize
    result = summarize(folder)
    summary = folder / f"summary-{time.time_ns()}.json"
    with summary.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(summary)
    for row in result["runs"]:
        print(row["index"], row["tunnel"], row["direction"], row.get("route"),
              row.get("failures", row.get("incomplete")))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

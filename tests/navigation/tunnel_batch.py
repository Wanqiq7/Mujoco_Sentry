"""Frozen 160-case RMUC campaign. Run each planned attempt at most once."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from functools import cache

from isolation import require_local_domain
from tunnel_record import digest
from tunnel_summary import read

from tunnel_matrix import CASES
from tunnel_contacts import PORTALS
from tunnel_run import ROOT, WORLD, sections


@cache
def route(name, sign):
    return sections(ROOT / WORLD / "world.yaml", name, sign)


def schedule():
    rows = []
    # Keep the short southern approach in bounds while varying its length.
    perturbations = [(0., 0.), (.07, 0.), (-.07, 0.), (0., .08), (0., -.08)]
    for k in range(20):
        lateral, turn = perturbations[k % 5]
        for (name, sign), (start, goal) in CASES.items():
            i = PORTALS[name].axis
            spawn = list(start)
            short = (name, sign) == ("lower_left", 1)
            extra = (0., -.02, .015, .03)[k//5] if short else (0., -.12, .12, .20)[k//5]
            spawn[i] = round(start[i] - sign * extra, 5)
            spawn[1-i] = round(start[1-i] + sign * (1 if i == 0 else -1) * lateral, 5)
            spawn[3] += turn
            _, low, high, lines = route(name, sign)
            rows.append(dict(id=f"{len(rows)+1:03}", tunnel=name, direction=sign,
                             spawn=spawn, goal=list(goal), seed=k+1, limit=34,
                             approach=dict(left_m=lateral, yaw_rad=turn, extra_m=extra,
                                           initial_speed_mps=0), axis="xy"[i], lines=lines,
                             corridor=[low, high]))
    return rows


def pending(root, jobs):
    ids = {job["id"] for job in jobs}
    if len(ids) != len(jobs):
        raise ValueError("duplicate case ID")
    for path in root.iterdir():
        if path.name.isdigit() and (path.name not in ids or not path.is_dir() or path.is_symlink()):
            raise ValueError(f"unexpected case: {path}")
    return [job for job in jobs if not (root / job["id"]).exists()]

RULES = dict(version="rmuc-11-v1", total=160, minimum_tasks=159, approach_m=.4, clear_m=.35,
             speed_below_mps=.1, slow_limit_s=.1, max_sample_s=.005, entry="folded and ready",
             contact_step_s=.001, roof_events=0, unready_entries=0, jumps=0,
             localization=dict(version="03-v1", xy_m=.45, yaw_deg=20, gap_s=.15, truth_age_s=.006,
                               start="exit", end="original terminal or deadline", corrections=True))


def write_new(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)


def freeze(root, build, workers):
    path = root / "manifest.json"
    if any(root.iterdir()):
        raise FileExistsError("campaign needs an empty directory")
    write_new(path, dict(batch=root.name, workers=workers, build=build, rules=RULES, jobs=schedule()))
    (root / "manifest.sha256").write_text(digest(path))


def verify(root, build=None):
    path = root / "manifest.json"
    if digest(path) != (root / "manifest.sha256").read_text():
        raise ValueError("changed manifest")
    data = read(path)
    if data["batch"] != root.name or data["rules"] != RULES or data["jobs"] != schedule():
        raise ValueError("wrong batch, rules, duplicate or omitted cases")
    if build is not None and data["build"] != build:
        raise ValueError("runtime changed, start a separate campaign")
    return data


def validate_case(case, job, expected_id):
    if case["run_id"] != expected_id or not case["contacts"] or any(
            case[k] != job[k] for k in ("spawn", "goal", "tunnel", "direction", "limit", "seed")):
        raise ValueError("foreign or mismatched case")


def fingerprint():
    prefix = Path(os.environ.get("NAVIGATION_PREFIX") or
                  Path.home() / "Sentry/navi_minco_bit_jazzy/install").resolve()
    install = ROOT / "dist/sentry"
    files = [ROOT / "run.bash", ROOT / "config/launch.yaml", ROOT / "config/simulation.yaml",
             ROOT / "config/experiment.yaml", Path(sys.executable),
             prefix / "icp_relocalization/lib/icp_relocalization/gicp_node",
             prefix / "point_lio/lib/libpoint_lio_component.so", prefix / "navi2/lib/navi2/nav_executor",
             prefix / "navi2/share/navi2/params/sentry1.yaml",
             prefix / "navi2/share/navi2/launch/navigation_launch.py"]
    files += [Path(__file__).with_name(f"tunnel_{stem}.py") for stem in (
        "run", "record", "localization_collect", "localization", "contacts", "summary")]
    for sub in ["libexec", "bin", "share/sentry/ros", "share/sentry/assets"]:
        files.extend(p for p in (install / sub).rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    return {str(p): digest(p) for p in sorted(files)}


def command(job):
    return [sys.executable, str(Path(__file__).with_name("tunnel_run.py").resolve()),
            job["tunnel"], str(job["direction"]), "--spawn", *map(str, job["spawn"]),
            "--goal", *map(str, job["goal"]), "--contacts", "--limit", str(job["limit"]),
            "--seed", str(job["seed"])]


def attempt(root, job, domain, build):
    if fingerprint() != build:
        raise ValueError("runtime changed before launch")
    slot = root / job["id"]
    slot.mkdir()
    dest = slot / f'{root.name}-{job["id"]}'
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), SENTRY_TUNNEL_RECORDING=str(dest))
    args = command(job)
    write_new(slot / "start.json", dict(id=job["id"], domain=domain, command=args,
                                       manifest=digest(root / "manifest.json"), start_ns=time.time_ns()))
    print("start", job["id"], job["tunnel"], job["direction"], domain, flush=True)
    with (slot / "run.log").open("x") as log:
        proc = subprocess.run(args, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
    stable = fingerprint() == build
    hashes = {p.name: digest(p) for p in dest.glob("*") if p.is_file()}
    write_new(slot / "finish.json", dict(code=proc.returncode, stable=stable, files=hashes, end_ns=time.time_ns()))
    print("finish", job["id"], proc.returncode, flush=True)
    if not stable:
        raise ValueError("runtime changed during run")


def execute(root, limit=None):
    require_local_domain()
    with (root / "manifest.json").open() as handle:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        manifest = verify(root, fingerprint())
        jobs = pending(root, manifest["jobs"])[:limit]
        count = manifest["workers"]
        first = int(os.environ["ROS_DOMAIN_ID"])
        # Each lane uses one isolated domain. Keep the lane on resume.
        def lane(n):
            for job in jobs:
                if (int(job["id"])-1) % count == n:
                    attempt(root, job, first+n, manifest["build"])

        with ThreadPoolExecutor(max_workers=count) as pool:
            list(pool.map(lane, range(count)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("freeze", "run", "report"))
    parser.add_argument("root", type=Path)
    parser.add_argument("--workers", type=int, default=1, choices=(1, 2))
    parser.add_argument("--limit", type=int, help="stop after N unstarted attempts")
    args = parser.parse_args()
    root = args.root.resolve()
    if args.action == "freeze":
        root.mkdir(parents=True)
        freeze(root, fingerprint(), args.workers)
        print(root, digest(root/"manifest.json"))
        return 0
    if args.action == "run":
        execute(root, args.limit)
    from tunnel_batch_report import report
    result = report(root, verify(root))
    path = root / f"summary-{time.time_ns()}.json"
    write_new(path, result)
    print(path, result["verdict"], result["tasks"], flush=True)
    return int(result["verdict"] != "pass")


if __name__ == "__main__":
    raise SystemExit(main())

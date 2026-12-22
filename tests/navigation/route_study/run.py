"""Run a navigation cost variant in a new private installation under the study folder."""

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import yaml

from measure import measure
from isolation import require_local_domain
from tunnel_record import record, digest
from tunnel_run import ROOT, WORLD


def patch_runtime(ros, entry=False):
    for name in ["recheck", "entry"] if entry else ["recheck"]:
        with Path(__file__).with_name(name + ".patch").open("rb") as source:
            subprocess.run(
                ["patch", "--batch", "--fuzz=0", "-p1"], cwd=ros, stdin=source, check=True
            )
    return digest(ros / "sentry_sim_runtime/tunnel_navigation.py")


def copy_simulator(destination, entry):
    destination.mkdir()
    shutil.copy2(ROOT / "run.bash", destination)
    for part in ("config", "dist/sentry"):
        shutil.copytree(
            ROOT / part, destination / part, ignore=shutil.ignore_patterns("__pycache__")
        )
    return patch_runtime(destination / "dist/sentry/share/sentry/ros", entry)


def install(args, prefix):
    if args.prefix.resolve() in prefix.parents:
        raise ValueError("choose an output outside the reference install")
    shutil.copytree(args.prefix, prefix, symlinks=True)
    profile = prefix / "navi2/share/navi2/params/sentry1.yaml"
    library = prefix / "minco_planner/lib/libminco_planner.so"
    if any(prefix not in p.parent.resolve().parents for p in (profile, library)):
        raise ValueError("profile and library must live inside the experiment")
    data = yaml.safe_load(profile.read_text())
    nav = data["nav_executor"]["ros__parameters"]
    nav["prior_map"]["cost_scaling_factor"] = args.scale
    if args.fine_map:
        nav["planner"]["rog_map"].update(resolution=0.04, inflation_resolution=0.04)
    smac = nav["planner"]["smac_2d"]
    if args.library:
        shutil.copy2(args.library, prefix / "variant.so")
        (prefix / "variant.so").replace(library)
        smac.update(route_model=args.model, trace_rejections=True)
    elif args.model != "legacy":
        raise ValueError("a built study library is required")
    if args.model == "time":
        timing = yaml.safe_load(args.timing.read_text())
        if set(timing) != {"passages", "cruise_mps"}:
            raise ValueError("timing file must contain only passages and cruise_mps")
        smac.update(timing)
    # Replace the symlink itself, never open the shared source for writing.
    new = prefix / "experiment.yaml"
    new.write_text(yaml.safe_dump(data))
    new.replace(profile)
    return dict(profile=digest(profile), library=digest(library))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--prefix", type=Path, default=Path.home() / "Sentry/navi_minco_bit_jazzy/install"
    )
    parser.add_argument("--scale", type=float, default=6.0)
    parser.add_argument("--model", choices=["legacy", "smooth", "time"], default="legacy")
    parser.add_argument("--library", type=Path)
    parser.add_argument("--timing", type=Path)
    parser.add_argument(
        "--recheck", action="store_true", help="Reassess large detours after exiting"
    )
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument(
        "--entry", action="store_true", help="Damp the eastbound home_left approach"
    )
    parser.add_argument("--fine-map", action="store_true", help="Test a 4 cm local grid")
    parser.add_argument("--goal", type=float, nargs=2, default=[21.049, 9.819])
    parser.add_argument("--limit", type=float, default=49.0)
    args = parser.parse_args()
    require_local_domain()
    if args.entry and not args.recheck:
        parser.error("--entry requires --recheck")
    if not math.isfinite(args.scale) or args.scale < 0:
        parser.error("expected a finite nonnegative scaling factor")
    if args.library and not args.library.is_file():
        parser.error("missing study library")
    marker = "Route study: A* search stamps enabled"
    if args.recheck and (not args.library or marker.encode() not in args.library.read_bytes()):
        parser.error("--recheck requires the study library built with search_stamp.patch")
    if (args.model == "time") != bool(args.timing):
        parser.error("supply --timing only for the time model")
    out = args.out.resolve()
    prefix = out.with_name("prefix-" + out.name)
    if out.exists():
        parser.error("use a new recording directory")
    identity = install(args, prefix)
    simulator = ROOT
    if args.recheck:
        simulator = out.with_name("sim-" + out.name)
        identity["recheck_runtime"] = copy_simulator(simulator, args.entry)
        identity["entry"] = args.entry
        identity["search_stamps"] = True
        os.environ["SENTRY_ROUTE_STUDY_PYTHON"] = "1"
    os.environ.update(NAVIGATION_PREFIX=str(prefix), SENTRY_TUNNEL_RECORDING=str(out))
    record(
        argparse.Namespace(
            tunnel="upper_right",
            direction=-1,
            spawn=[4.6, 7.3, 0.143, 0.04],
            goal=args.goal,
            seed=args.seed,
            limit=args.limit,
            contacts=True,
        ),
        simulator,
        WORLD,
        baseline_launch=True,
    )
    (out / "variant.json").write_text(json.dumps(dict(**identity, command=sys.argv)))
    log = (out / "console.log").read_text()
    if args.fine_map and "resolution=0.040," not in log:
        raise RuntimeError("unexpected dynamic grid resolution")
    if args.library and (b"Route study: cell-centred ESDF" in args.library.read_bytes()) != (
        "Route study: cell-centred ESDF" in log
    ):
        raise RuntimeError("unexpected distance field implementation")
    if args.entry != ("Entry damping enabled" in log):
        raise RuntimeError("unexpected entry control")
    if args.recheck != ("Bounded detour recheck enabled" in log) or (
        args.recheck and marker not in log
    ):
        raise RuntimeError("unexpected recheck runtime")
    if args.library and f"route_model={args.model}" not in log:
        raise RuntimeError("missing SMAC model confirmation")
    result = measure(out)
    if (result["model"], result["scale"]) != (args.model, args.scale):
        raise RuntimeError("unexpected effective profile")
    print(json.dumps(result), flush=True)

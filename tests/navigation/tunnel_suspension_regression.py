"""Independent closed-loop chassis controls. Run check_clearance.bash --suspension-regression."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import yaml

from tunnel_matrix import CASES
from tunnel_run import ROOT, WORLD, measure, sections


def classify(contact, gap_mm, steps, crossed):
    if not contact or not contact["complete"] or contact["sampled_steps"] != steps:
        return "incomplete"
    if contact["roof_steps"]:
        return "contact"
    if not crossed or gap_mm is None or not math.isfinite(gap_mm):
        return "incomplete"
    return "clear" if gap_mm > 0 else "overlap"


def crossing(poses, final, axis, sign, low, high, lines):
    # Score every recorded physics step. The final control sample arrives
    # immediately before EOF, so it has no associated solver step.
    def samples():
        with poses.open() as stream:
            for line in stream:
                if line.startswith("pose "):
                    _, step, x, y, _ = line.split(maxsplit=4)
                    if int(step) < 700:
                        continue
                    along, across = (x, y) if axis == "x" else (y, x)
                    yield int(step) * .001, float(along), float(across), 0., 0.
        if final:
            yield final["step"] * .001, final["along"], final["across"], 0., 0.

    if not final:
        return dict.fromkeys(lines), False
    result = measure(samples(), .7, final["step"] * .001, sign, low, high, lines)
    times = result["lines"]
    return times, not result["gaps_s"] and all(t is not None for t in times.values())


def control(out, python, name, sign):
    from sentry_sim_runtime.kinematics import adapt_command
    from sentry_sim_runtime.passage_control import PassageControl, approach_distances
    from sentry_sim_runtime.tunnel_geometry import Tunnel, wrap

    world = ROOT / WORLD / "world.yaml"
    spec = yaml.safe_load(world.read_text())
    dim = spec["autonomous_tunnel"][name]
    axis, low, high, lines = sections(world, name, sign)
    a, b = ("west", "east") if axis == "x" else ("south", "north")
    tunnel = Tunnel(dim[a + "_entry"], dim[b + "_entry"], dim[a + "_clear"], dim[b + "_clear"],
                    dim["roof_" + a], dim["roof_" + b], low, high, axis=axis)
    x, y, z, yaw = CASES[name, sign][0]
    center = y if axis == "x" else x
    folder = out / f"{name}_{sign}"
    folder.mkdir()
    steps = 12500
    cmd = [out / "probe", "closed-loop", str(steps), "--assets", ROOT / "assets",
           "--config", ROOT / "config/simulation.yaml", "--scene", "rmuc-2026",
           "--xml", folder / "sentry.xml", "--rebuild-xml", "--headless", "--no-lidar",
           "--spawn-x", str(x), "--spawn-y", str(y), "--spawn-z", str(z),
           "--spawn-yaw", str(yaw)]
    controller = PassageControl(spec["tunnel_recovery_max_speed"])
    final = None
    rows = []
    with (folder / "poses.txt").open("x") as poses, subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=poses, stderr=subprocess.PIPE, text=True,
            env=dict(os.environ, SENTRY_CONTACT_DIR=str(folder))) as proc:
        for line in proc.stderr:
            if not line.startswith("control "):
                print(line, file=sys.stderr, end="")
                continue
            step, u, v, angle, offset, vx, vy = map(float, line.split()[1:])
            along, across = tunnel.local_coordinates(u, v)
            if sign * (along - lines["clear"]) >= 0:
                final = dict(step=int(step), along=along, across=across)
                steps = int(step)
                proc.stdin.close()
                break
            _, clear, roof = approach_distances(tunnel, sign, along)
            # Pose is already folded in this isolated test. Exercise the same
            # control law, including yaw and lateral corrections, without DDS.
            speed, lateral, omega = controller.command(
                wrap(yaw - angle - offset), center - across, spec["tunnel_passage_speed"] * sign,
                along=along, now=step*.001, clear=clear, roof=roof, ready=True)
            request = adapt_command("omni", *tunnel.map_coordinates(speed, lateral), omega, angle)
            rows.append(dict(step=step, along=along, across=across,
                             measured_mps=math.hypot(vx, vy), command_body=request))
            print(*request, file=proc.stdin, flush=True)
        if proc.wait():
            raise RuntimeError(f"simulation failed for {folder}")
    (folder / "drive.json").write_text(json.dumps(dict(command=list(map(str, cmd)), samples=rows, final=final)))
    with (folder / "result.json").open("x") as output:
        subprocess.run([python, Path(__file__).with_name("tunnel_clearance.py"), folder, name],
                       stdout=output, check=True)
    result = json.loads((folder / "result.json").read_text())
    gap = result["face"]["mm"] if result["face"] else None
    times, crossed = crossing(folder / "poses.txt", final, axis, sign, low, high, lines)
    contact = result["observed"]
    verdict = classify(contact, gap, steps, crossed)
    return dict(case=folder.name, lines_s=times, crossed=crossed, gap_mm=gap,
                roof_steps=contact["roof_steps"] if contact else None,
                command_s=steps*.001 - .7, verdict=verdict,
                requested_mps=spec["tunnel_passage_speed"] * sign)


def run(out, python):
    sys.path.insert(0, str(ROOT / "ros"))
    reports = []
    for name, sign in CASES:
        if name not in ("home_left", "lower_right", "upper_right"):
            continue
        if name == "upper_right" and sign < 0:
            continue
        row = control(out, python, name, sign)
        print(row, flush=True)
        reports.append(row)
        (out / "summary.json").write_text(json.dumps(reports, indent=2, allow_nan=False))
    return len(reports) == 5 and all(r["verdict"] == "clear" for r in reports)


if __name__ == "__main__":
    raise SystemExit(0 if run(Path(sys.argv[1]), sys.argv[2]) else 1)

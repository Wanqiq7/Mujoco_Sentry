"""Offline, isolated 1 ms CMD observations. No ROS graph, devices or wall-clock timers."""

import argparse
from dataclasses import asdict, dataclass, replace
from functools import cache
import json
import math
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PROBE = ROOT / "build/tests/navigation/sentry-navigation-check"
FIELDS = (
    "tick",
    "source",
    "remote_motion",
    "navigation_motion",
    "rc_online",
    "vx",
    "vy",
    "wz",
)


def first_difference(expected, actual):
    if not expected and not actual:
        return {"index": 0, "error": "no observations"}
    for i, (a, b) in enumerate(zip(expected, actual)):

        def equal(k):
            if k not in a or k not in b or type(a[k]) is not type(b[k]):
                return False
            if k in ("vx", "vy", "wz"):
                return (
                    all(math.isfinite(x) for x in (a[k], b[k]))
                    and abs(a[k] - b[k]) <= 1e-5
                )
            return a[k] == b[k]

        fields = sorted(k for k in a.keys() | b.keys() if not equal(k))
        if fields:
            return dict(index=i, fields=fields, reference=a, session=b)
    if len(expected) != len(actual):
        return dict(
            index=min(len(expected), len(actual)), sizes=[len(expected), len(actual)]
        )
    return None


@dataclass(frozen=True)
class Input:
    delivered: bool = True
    upstream: bool | None = None  # None: normal one-to-one source/delivery
    link_available: bool = True
    x: float = 1.0
    y: float = 0.0
    w: float = 0.0
    yaw: float = 0.0
    rate: float = 0.0
    age: int = 0
    received: int = 0
    odom: int = 0
    odom_received: int = 0
    invalid: bool = False
    reset: bool = False


@cache
def timing():
    from ament_index_python.packages import get_package_share_directory
    from parameters import literals

    path = (
        Path(get_package_share_directory("ros2_libxr")) / "launch/ros2_libxr_launch.py"
    )
    defaults = literals(path, "DeclareLaunchArgument")
    fields = ("command_timeout", "odom_timeout", "rotate_latency", "chassis_yaw_offset")
    return {field: float(defaults[field]) for field in fields}


def run(mode, rows, yaw=0.0):
    with tempfile.TemporaryDirectory(prefix="navigation-replay-") as directory:
        args = [str(PROBE), mode]
        if mode == "reference":
            args.extend(map(str, timing().values()))
        else:
            args += [
                "--assets",
                str(ROOT / "assets"),
                "--config",
                str(ROOT / "config/simulation.yaml"),
                "--scene",
                "template",
                "--spawn-yaw",
                str(yaw),
                "--xml",
                str(Path(directory) / "model.xml"),
                "--no-lidar",
            ]
        data = "".join(" ".join(map(str, row)) + "\n" for row in rows)
        out = subprocess.run(
            args, input=data, stdout=subprocess.PIPE, check=True, text=True, timeout=60
        )
    cmd, bridge = [], []
    for line in out.stdout.splitlines():
        if line.startswith("CMD "):
            values = line.split()[1:]
            cmd.append(
                dict(
                    zip(
                        FIELDS,
                        [*map(int, values[:5]), *map(float, values[5:])],
                        strict=True,
                    )
                )
            )
        if line.startswith("REF "):
            _, valid, last, fresh, x, y, w = line.split()
            bridge.append(
                dict(
                    valid=bool(int(valid)),
                    last_ms=int(last),
                    fresh=bool(int(fresh)),
                    body=list(map(float, (x, y, w))),
                )
            )
    if (
        [r["tick"] for r in cmd] != list(range(len(rows)))
        or not cmd
        or (mode == "reference" and len(bridge) != len(rows))
    ):
        raise ValueError(f"{mode}: missing or out-of-order samples")
    return cmd, bridge


def reference(events):
    return run(
        "reference",
        [
            (
                int(e.delivered),
                e.x,
                e.y,
                e.w,
                e.yaw,
                e.rate,
                e.age,
                e.received,
                e.odom,
                e.odom_received,
                int(e.invalid),
            )
            for e in events
        ],
    )


def boundaries():
    cases = []
    for field, limit in [
        ("age", 150),
        ("received", 150),
        ("odom", 300),
        ("odom_received", 300),
    ]:
        for t in sorted({-1, 0, limit - 1, limit, limit + 1, 200, 250}):
            cases.append((Input(**{field: t}), 0 <= t <= limit))
    cases.extend(
        [
            (Input(invalid=True), False),
            (Input(x=0.0), True),
            (Input(x=33.0), False),
            (Input(), True),
        ]
    )
    _, observed = reference([e for e, _ in cases])
    for (e, valid), actual in zip(cases, observed, strict=True):
        if actual["valid"] != valid or actual["fresh"] != valid:
            raise ValueError((e, actual))
    return [dict(input=asdict(e), **row) for (e, _), row in zip(cases, observed)]


def cases():
    for name, event in [
        ("stop", Input(x=0.0)),
        ("forward", Input()),
        ("reverse", Input(x=-1.0)),
        ("left", Input(x=0.0, y=1.0)),
        ("right", Input(x=0.0, y=-1.0)),
        ("combined", Input(x=0.4, y=-0.6, w=0.35, yaw=0.8, rate=0.5)),
    ]:
        yield name, [
            replace(event, delivered=t % 10 == 0, age=t % 10, received=t % 10)
            for t in range(401)
        ]
    for name in ["upstream", "downstream", "repeat", "withdraw", "zero", "never"]:
        events = []
        for t in range(321):
            event = Input(delivered=t % 10 == 0)
            if t < 310:
                if name == "upstream":
                    event = Input(
                        delivered=t % 10 == 0, age=t, received=t, upstream=t == 0
                    )
                if name == "downstream":
                    event = Input(
                        delivered=t == 0, upstream=t % 10 == 0, link_available=t == 0
                    )
                if name == "repeat":
                    event = Input(
                        delivered=t in (0, 140),
                        upstream=t % 10 == 0,
                        link_available=t in (0, 140),
                    )
                if name == "withdraw":
                    event = Input(delivered=t in (0, 100), invalid=t == 100)
                if name == "zero":
                    event = Input(delivered=t % 10 == 0, x=1.0 if t < 100 else 0.0)
                if name == "never":
                    event = Input(delivered=False)
            events.append(event)
        yield name, events


def check_timing(name, bridge):
    # These are fixed contract examples, not a second implementation of the tracker.
    checks = {
        "upstream": [(150, True), (151, True), (160, False)],
        "downstream": [(149, True), (150, False), (200, False)],
        "repeat": [(150, True), (289, True), (290, False)],
        "withdraw": [(100, False)],
        "zero": [(100, True)],
        "never": [(0, False), (309, False)],
    }
    for t, expected in checks.get(name, []) + [(310, True)]:
        if bridge[t]["fresh"] != expected:
            raise ValueError((name, t, expected, bridge[t]))


def stopped(row):
    return all(abs(row[field]) <= 1e-5 for field in ("vx", "vy", "wz"))


def timing_difference(reference, session):
    def states(trace):
        return [
            dict(tick=row["tick"], source=row["source"], stopped=stopped(row))
            for row in trace
        ]

    return first_difference(states(reference), states(session))


def verify_reset(trace, reset_tick):
    if (
        not 0 < reset_tick < len(trace)
        or stopped(trace[reset_tick - 1])
        or not all(map(stopped, trace[reset_tick:]))
    ):
        raise ValueError("missing pre-reset motion or stale command after reset")


def main():
    from legacy import replay_adapter

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "output", type=Path, help="new results directory (strict mismatch: exit 1)"
    )
    parser.add_argument("--suite", choices=("all", "motion", "expiry"), default="all")
    args = parser.parse_args()
    args.output.mkdir(parents=True)

    def write(name, data):
        (args.output / (name + ".json")).write_text(
            json.dumps(data, allow_nan=False) + "\n"
        )

    write("timing", timing())
    write("boundaries", boundaries())
    for mode in ("pad", "session"):
        # Reset is an event, not a fictional zero-speed frame.
        trace, _ = run(
            mode,
            [[1, 1, 0, 0, 0]]
            + [[0, 0, 0, 0, 0]] * 60
            + [[0, 0, 0, 0, 1]]
            + [[0, 0, 0, 0, 0]] * 300,
        )
        write("reset-" + mode, trace)
        verify_reset(trace, 61)
    differences = {}
    expiry = {}
    for name, events in cases():
        motion = name in ("stop", "forward", "reverse", "left", "right", "combined")
        if args.suite != "all" and motion != (args.suite == "motion"):
            continue
        expected, bridge = reference(events)
        if first_difference(expected, expected) or not first_difference(
            expected, expected[:-1]
        ):
            raise ValueError("invalid self-comparison or missed missing sample")
        if name == "forward":
            swapped = [dict(row, vx=row["vy"], vy=row["vx"]) for row in expected]
            if not first_difference(expected, swapped):
                raise ValueError("missed swapped axes")
        if name == "withdraw":
            altered = events.copy()
            altered[100] = Input(x=0.0)
            stopped, _ = reference(altered)
            mismatch = first_difference(expected, stopped)
            if (
                not mismatch
                or mismatch["index"] != 100
                or "source" not in mismatch["fields"]
            ):
                raise ValueError("withdrawal indistinguishable from a valid stop")
        check_timing(name, bridge)
        rows = replay_adapter(events)
        for mode in ("session", "pad"):
            actual, _ = run(mode, rows, events[0].yaw)
            diff = first_difference(expected, actual)
            key = name + "-" + mode
            if not motion:
                expiry[key] = dict(
                    first=timing_difference(expected, actual),
                    reference_200=expected[200],
                    session_200=actual[200],
                )
            if diff is not None:
                differences[key] = diff
                print(key, diff)
            write(
                key,
                dict(
                    inputs=list(map(asdict, events)),
                    bridge=bridge,
                    legacy_input=rows,
                    reference=expected,
                    session=actual,
                    first_difference=diff,
                ),
            )
    write("expiry", expiry)
    write("differences", differences)
    if expiry:
        failures = sum(item["first"] is not None for item in expiry.values())
        print(
            f"{failures}/{len(expiry)} timing mismatches; report: {args.output / 'expiry.json'}"
        )
    if args.suite == "expiry":
        return int(not expiry or failures > 0)
    print(f"{len(differences)} divergent CMD traces; report: {args.output}")
    return int(bool(differences) or any(item["first"] for item in expiry.values()))


if __name__ == "__main__":
    raise SystemExit(main())

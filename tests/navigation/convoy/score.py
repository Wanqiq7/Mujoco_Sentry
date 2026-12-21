"""Score a closed-loop convoy run offline, including interrupted runs."""

import argparse
import json
from pathlib import Path

import numpy as np

CARS = ("red", "blue", "cyan", "orange")
STAGES = {"all": range(1, 9), "sw": (1, 2), "ne": (5, 6), "nw": (7, 8)}
# Direction of motion expected from each patrol during an encounter.
ENCOUNTERS = {
    "2": {"red": (-1, 0), "blue": (-1, 1)},
    "6": {"cyan": (1, 0)},
    "8": {"red": (1, 0), "blue": (1, 0)},
}
HEADER = (
    "t,x,y,red_x,red_y,blue_x,blue_y,cyan_x,cyan_y,orange_x,orange_y,"
    "primary_mask,cart_mask,incomplete"
)


def read_trace(out):
    files = list(out.glob("convoy-*.csv"))
    if len(files) != 1:
        raise ValueError("expected one uninterrupted convoy trace")
    with files[0].open() as stream:
        if stream.readline().strip() != HEADER:
            raise ValueError("invalid convoy header")
        rows = np.loadtxt(stream, delimiter=",", ndmin=2)
    n = len(rows)
    with files[0].open("rb") as stream:
        stream.seek(max(0, files[0].stat().st_size - 64))
        if stream.read().splitlines()[-1] != f"#end,{n}".encode():
            raise ValueError("incomplete trace footer")
    if (
        n < 2
        or rows.shape[1] != 14
        or not np.isfinite(rows).all()
        or not np.array_equal(rows[:, 0], np.arange(1, n + 1) / 1000)
        or not np.isin(rows[:, 11:13], np.arange(16)).all()
        or rows[:, 13].any()
    ):
        raise ValueError("invalid samples or incomplete contact evidence")
    return rows


def measure(rows, mission):
    t = rows[:, 0]
    xy = rows[:, 1:3]
    carts = rows[:, 3:11].reshape(-1, 4, 2)
    gap = np.linalg.norm(carts - xy[:, None, :], axis=2)
    primary, other = rows[:, 11:13].astype(int).T
    goals, sent, reached = (mission[k] for k in ("goals", "sent", "reached"))
    stages = list(map(str, STAGES[mission["scenario"]]))
    if (
        set(goals) != set(stages)
        or set(sent) != set(stages[: len(sent)])
        or set(reached) != set(stages[: len(reached)])
        or len(reached) > len(sent)
        or len(sent) > len(reached) + 1
    ):
        raise ValueError("missing or out-of-order goals")
    coords = np.asarray([goals[k] for k in stages], dtype=float)
    if coords.shape != (len(stages), 3) or not np.isfinite(coords).all():
        raise ValueError("invalid goal coordinates")
    errors = {}
    last = 0
    for key in stages[: len(sent)]:
        start = sent[key]
        last_end = reached.get(key, t[-1])
        if not last <= start <= last_end <= t[-1]:
            raise ValueError("goal times outside trace or out of order")
        last = last_end
        if key in reached:
            errors[key] = round(
                float(np.linalg.norm(xy[t.searchsorted(last)] - goals[key][:2])), 4
            )

    encounters = {}
    for key, expected in ENCOUNTERS.items():
        if key not in stages:
            continue
        encounters[key] = {}
        for name, direction in expected.items():
            if key not in sent:
                encounters[key][name] = {"met": False, "status": "not dispatched"}
                continue
            i = CARS.index(name)
            velocity = np.gradient(carts[:, i], 0.001, axis=0)
            speed = np.linalg.norm(velocity, axis=1)
            along = velocity @ direction / np.linalg.norm(direction)
            window = (t >= sent[key]) & (t <= reached.get(key, t[-1]))
            moving = window & (speed >= 0.30) & (along >= 0.90 * speed)
            if not moving.any():
                encounters[key][name] = {"met": False, "status": "no matching motion"}
                continue
            j = np.argmin(np.where(moving, gap[:, i], np.inf))
            encounters[key][name] = {
                "met": bool(gap[j, i] <= 2.0),
                "moving_min_m": round(float(gap[j, i]), 4),
                "time_s": float(t[j]),
                "speed_m_s": round(float(speed[j]), 3),
                "contact_ms": int(
                    np.count_nonzero(window & ((primary & (1 << i)) != 0))
                ),
            }

    final = stages[-1]
    return {
        "ticks": len(t),
        "min_center_m": {
            car: round(float(gap[:, i].min()), 4) for i, car in enumerate(CARS)
        },
        "primary_contact_ms": int(np.count_nonzero(primary)),
        "cart_contact_ms": int(np.count_nonzero(other)),
        "primary_by_car_ms": {
            car: int(np.count_nonzero(primary & (1 << i))) for i, car in enumerate(CARS)
        },
        "encounters": encounters,
        "arrival_error_m": errors,
        "endpoint_error_m": (
            round(float(np.linalg.norm(xy[-1] - goals[final][:2])), 4)
            if final in reached
            else None
        ),
    }


def score(out):
    failures = []
    report = {"passed": False, "failures": failures}
    try:
        mission = json.loads((out / "mission.json").read_text())
        report.update(
            scenario=mission["scenario"],
            reached=list(mission["reached"]),
            expected=len(STAGES[mission["scenario"]]),
            reason=mission["reason"],
        )
        if mission.get("returncode") != 0:
            failures.append("unclean shutdown")
        if (
            mission["reason"] != "complete"
            or len(report["reached"]) != report["expected"]
        ):
            failures.append("incomplete route")
        report.update(measure(read_trace(out), mission))
        if mission.get("gui") or "trail_samples" in mission:
            report["trail_samples"] = mission.get("trail_samples", 0)
            report["diagnostics"] = mission["diagnostics"]
            if not report["trail_samples"] or not all(
                mission["diagnostics"].get(key)
                for key in ("tracks", "speeds", "velocity", "velocity_delta")
            ):
                failures.append("incomplete RViz diagnostics")
        if report["primary_contact_ms"] or report["cart_contact_ms"]:
            failures.append("vehicle contact")
        if not all(
            car["met"]
            for stage in report["encounters"].values()
            for car in stage.values()
        ):
            failures.append("missing encounters")
        audit = json.loads((out / "audit-result.json").read_text())
        if audit.get("unchanged") is not True:
            failures.append("navigation audit failed")
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        failures.append(f"invalid evidence: {exc}")
    report["passed"] = not failures
    result = json.dumps(report, indent=2, allow_nan=False)
    (out / "summary.json").write_text(result + "\n")
    print(result)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    raise SystemExit(0 if score(parser.parse_args().out)["passed"] else 1)

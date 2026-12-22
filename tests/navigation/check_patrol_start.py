"""Check a stationary default RMUC full/navigation cold start in a run directory."""
import csv
import math
from pathlib import Path
from statistics import mean
import sys


def check(directory):
    with (directory / "gicp-results.csv").open() as stream:
        fixes = [row for row in csv.DictReader(stream) if row["localized"] == "1"]
    assert fixes, "GICP never localized"
    first = float(fixes[0]["ros_time"])
    assert first >= 4, "Invalid first GICP time, check /clock startup before scoring"
    with (directory / "simulation.csv").open() as stream:
        samples = [(float(r["t_s"]), float(r["big_yaw_joint_rad"]))
                   for r in csv.DictReader(stream)]
    angles = [angle for t, angle in samples if 4 <= t <= first + 1]
    excursion = math.degrees(max(angles) - min(angles))
    assert excursion < 0.5, f"Yaw moved {excursion:.2f} deg during initialization"
    assert 0 < float(fixes[0]["tx"]) < 14.6, "Wrong RMUC half"
    start = next((t for t, a in samples if t > first and abs(a - angles[-1]) > 0.1), None)
    assert start is not None, "Patrol never started"
    end, angle = samples[-1]
    assert end >= start + 9, "Record at least two full turns after release"
    speed = math.degrees(angle - angles[-1]) / (end - start)
    assert 85 < speed < 95, f"Unexpected patrol speed {speed:.2f} deg/s"
    assert float(fixes[-1]["ros_time"]) >= end - 1, "Lost GICP tracking"
    positions = [[float(r[k]) for k in ("tx", "ty", "tz")] for r in fixes]
    peak = max(math.dist(positions[0], p) for p in positions)
    yaw = max(abs(math.remainder(float(r["yaw"]) - float(fixes[0]["yaw"]), math.tau))
              for r in fixes)
    # Separate periodic registration corrections from accumulated drift by
    # comparing complete revolutions at the firmware's 90 deg/s patrol rate.
    centers = []
    for i in range(int((end - start) / 4)):
        turn = [p for r, p in zip(fixes, positions)
                if i <= (float(r["ros_time"]) - start) / 4 < i + 1]
        assert len(turn) >= 8, f"Insufficient GICP samples in turn {i + 1}"
        centers.append(tuple(map(mean, zip(*turn))))
    drift = max(math.dist(centers[0], center) for center in centers)
    print(f"Fix {first:.3f}s, hold {excursion:.3f} deg, patrol {speed:.2f} deg/s, "
          f"peak {peak:.4f} m / {math.degrees(yaw):.3f} deg, "
          f"max change of turn mean {drift:.4f} m over {len(centers)} turns")
    assert peak < 0.10 and yaw < math.radians(1), "Large camera_init excursion"
    assert drift < 0.05, "Accumulating camera_init drift"


if __name__ == "__main__":
    check(Path(sys.argv[1]))

"""Export goal outcomes and spatially separate west entry contacts from later contacts."""

import csv
import json
from pathlib import Path
import sys
import numpy as np
import yaml

from summarize import read


def score(folder):
    row = read(folder)
    case = json.loads((folder / "route-report.json").read_text())
    bounds = yaml.safe_load((folder / "world.yaml").read_text())["autonomous_tunnel"]["home_left"]
    if row["cleared"].startswith("home_left"):
        entry = {}
        for step, contacts in case["body_contacts"].items():
            for _, distance, x, y, _ in contacts:
                if (
                    bounds["west_entry"] - 0.4 <= x < bounds["roof_west"]
                    and bounds["south"] - 0.1 <= y <= bounds["north"] + 0.1
                ):
                    entry[step] = max(entry.get(step, 0.0), -1000 * distance)
        row["entry_ms"] = len(entry)
        row["entry_depth_mm"] = round(max(entry.values(), default=0.0), 3)
        with (folder / "simulation.csv").open() as stream:
            points = [
                (float(r["chassis_x_m"]), float(r["chassis_y_m"]), float(r["meas_vy_world_mps"]))
                for r in csv.DictReader(stream)
            ]
        trajectory = np.asarray(points)
        region = trajectory[
            (trajectory[:, 0] >= bounds["west_entry"])
            & (trajectory[:, 0] < bounds["west_clear"])
            & (trajectory[:, 1] > bounds["south"])
            & (trajectory[:, 1] < bounds["north"])
        ]
        if len(region):
            row["peak_y_m"] = round(region[:, 1].max(), 4)
            row["vy_at_12_55_mps"] = round(region[np.argmin(abs(region[:, 0] - 12.55)), 2], 3)
    for key in ("entry_ms", "entry_depth_mm", "peak_y_m", "vy_at_12_55_mps"):
        row.setdefault(key, None)
    return row


if __name__ == "__main__":
    rows = [score(Path(arg)) for arg in sys.argv[1:]]
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)

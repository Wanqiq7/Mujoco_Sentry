"""Compare both ESDF samplers on the same local occupancy frames near the upper-right opening."""

import csv
from pathlib import Path
import re
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import yaml

from diagnose import PORTAL, connected, static_free


def weights(f):
    return 0.5 * f * (f - 1), 1 - f * f, 0.5 * f * (f + 1)


def quadratic(field, x, y):
    ix, iy = np.floor(x).astype(int), np.floor(y).astype(int)
    return sum(
        wx * wy * field[iy + j, ix + i]
        for i, wx in enumerate(weights(x - ix), -1)
        for j, wy in enumerate(weights(y - iy), -1)
    )


def frames(folder):
    log = (folder / "console.log").read_text()
    after = log.partition("Cleared tunnel home_left;")[2]
    search = re.search(r"Route handoff .*?search_ns=(\d+)", after)
    if not search:
        return
    origin = int(search[1])
    planner = yaml.safe_load((folder / "navigation.yaml").read_text())["nav_executor"][
        "ros__parameters"
    ]["planner"]
    config = planner["rog_map"]["field"]
    if config["interpolation"] != "quadratic" or config["inflation_radius"] != 0.0:
        raise ValueError("expected RMUC quadratic field without additional inflation")
    radius = planner["minco_optimizer"]["collision_dist"]
    free = static_free(folder)
    yy, xx = np.nonzero(free[PORTAL])
    xx += PORTAL[1].start
    yy += PORTAL[0].start
    xyz = np.column_stack(((xx + 0.5) * 0.05, (yy + 0.5) * 0.05, np.zeros_like(xx)))
    with np.load(folder.with_suffix(".npz")) as data:
        keys = set(data.files)
        for t in sorted({int(k.split("_")[0]) for k in keys}):
            dt = (t - origin) * 1e-9
            names = [
                f"{t}_{key}" for key in ("tf", "info", "layer_value_static", "layer_value_dynamic")
            ]
            if not -0.5 <= dt <= 2.0 or not keys.issuperset(names):
                continue
            tf, info, static, dynamic = (data[name] for name in names)
            res = round(info[2], 6)
            xy = Rotation.from_quat(tf[3:]).inv().apply(xyz - tf[:3])[:, :2]
            pixels = (xy - info[:2]) / res
            if (pixels < 1.5).any() or (pixels >= np.array(static.shape[::-1]) - 1).any():
                continue
            occupied = (static == 100) | (dynamic == 100)
            field = res * (distance_transform_edt(~occupied) - distance_transform_edt(occupied))
            old = quadratic(field, *pixels.T)
            new = quadratic(field, *(pixels - 0.5).T)

            def path(values):
                mask = free.copy()
                mask[yy, xx] = values >= radius
                return int(connected(mask))

            yield dict(
                run=folder.name,
                relative_s=round(dt, 4),
                old_open=path(old),
                new_open=path(new),
                newly_blocked=int(((old >= radius) & (new < radius)).sum()),
                newly_open=int(((old < radius) & (new >= radius)).sum()),
            )


if __name__ == "__main__":
    entries = [row for f in sys.argv[1:] for row in frames(Path(f))]
    if not entries:
        raise SystemExit("no complete upper-right map frames")
    writer = csv.DictWriter(sys.stdout, fieldnames=entries[0].keys())
    writer.writeheader()
    writer.writerows(entries)

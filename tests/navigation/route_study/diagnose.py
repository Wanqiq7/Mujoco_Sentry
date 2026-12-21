"""Check whether sampled ESDF rejections disconnect the RMUC upper-right passage."""

import re
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, label
import yaml


def static_free(folder):
    meta = yaml.safe_load((folder / "map.yaml").read_text())
    nav = yaml.safe_load((folder / "navigation.yaml").read_text())["nav_executor"][
        "ros__parameters"
    ]
    footprint = yaml.safe_load(nav["prior_map"]["footprint"])
    radius = max(np.hypot(x, y) for x, y in footprint) + nav["prior_map"]["footprint_padding"]
    raw = np.asarray(Image.open(meta["image"]))[::-1]
    if raw.shape != (300, 583) or meta["resolution"] != 0.05 or meta["origin"] != [0, 0, 0]:
        raise ValueError("Expected the RMUC 2026 prior map")
    free = distance_transform_edt(raw >= 255 * (1 - meta["occupied_thresh"])) * 0.05 > radius
    free &= raw > 255 * (1 - meta["free_thresh"])

    return free


PORTAL = np.s_[230:277, 378:394]


def connected(mask):
    cc, _ = label(mask[PORTAL], np.ones((3, 3)))
    return bool((set(cc[0]) & set(cc[-1])) - {0})


def diagnose(folder):
    free = static_free(folder)

    if not connected(free):
        raise ValueError("passage disconnected on the static prior")
    (log,) = (folder / "ros-log").glob("nav_executor*.log")
    for line in log.read_text().splitlines():
        if "global search input:" in line:
            query = re.search(r"start_world=(\S+).*goal_world=(\S+)", line).groups()
        if "blocked indices:" in line:
            blocked = np.array(line.split("blocked indices:")[1].split(), dtype=int)
            mask = free.copy()
            mask.flat[blocked] = False
            if 15 < float(query[0][1:].split(",")[0]) < 18 and ",13." in query[0]:
                print(
                    folder.name,
                    *query,
                    "disconnected" if not connected(mask) else "no cut observed",
                    "rejected cells in passage:",
                    int((free & ~mask)[PORTAL].sum())
                )


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        diagnose(Path(arg))

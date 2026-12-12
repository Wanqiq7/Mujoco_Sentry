"""Validate every 5 cm map cell against the MuJoCo obstacles, in map coordinates."""

import argparse
import csv
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image
import yaml


def verify(worlds, maps, metadata):
    spec = yaml.safe_load((worlds / "scenes.yaml").read_text())["slalom"]
    if spec["spawn"] != dict(x=2, y=1, z=0.037, yaw=0):
        raise ValueError("wrong spawn")
    image = np.array(Image.open(maps / metadata["image"]))[::-1]
    resolution = metadata["resolution"]
    if (
        image.shape != (160, 220)
        or resolution != 0.05
        or metadata["negate"]
        or metadata["origin"][2]
    ):
        raise ValueError(
            "wrong map dimensions, resolution, rotation or occupancy encoding"
        )
    y, x = (np.indices(image.shape) + 0.5) * resolution
    x += metadata["origin"][0]
    y += metadata["origin"][1]
    walls = np.zeros(image.shape, bool)
    boxes = ET.parse(worlds / spec["file"]).findall("./worldbody/geom")
    if len(boxes) != 8:
        raise ValueError("expected four walls and four turns")
    for box in boxes:
        cx, cy, cz = map(float, box.get("pos").split())
        hx, hy, hz = map(float, box.get("size").split())
        a = float(box.get("euler", "0 0 0").split()[2])
        if box.get("type") != "box" or cz != hz or hz != 0.45:
            raise ValueError(box.attrib)
        c, s = math.cos(a), math.sin(a)
        # The source rounded a diamond's side length to six decimal places.
        walls |= (abs(c * (x - cx) + s * (y - cy)) <= hx + 1e-6) & (
            abs(c * (y - cy) - s * (x - cx)) <= hy + 1e-6
        )
    mismatch = np.count_nonzero(walls != (image < 128))
    if mismatch:
        raise ValueError(f"{mismatch} different occupancy cells")
    for name, count in [("waypoints.csv", 13), ("waypoints_21.csv", 21)]:
        with (maps / name).open() as stream:
            points = [
                (float(row["pose_x"]), float(row["pose_y"]))
                for row in csv.DictReader(stream)
            ]
        if len(points) != count or points[-1] != (8, 7):
            raise ValueError(f"wrong route: {name}")
        for px, py in [(2, 1), *points]:
            if (
                not (0 <= px < 11 and 0 <= py < 8)
                or walls[int(py / resolution), int(px / resolution)]
            ):
                raise ValueError(f"blocked point {px},{py}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", type=Path, help="installed navi2 maps/slalom directory")
    parser.add_argument(
        "--worlds",
        type=Path,
        default=Path(__file__).resolve().parents[2] / "assets/worlds",
    )
    args = parser.parse_args()
    metadata = yaml.safe_load((args.maps / "slalom.yaml").read_text())
    verify(args.worlds, args.maps, metadata)
    try:
        verify(args.worlds, args.maps, dict(metadata, origin=[0.05, 0, 0]))
    except ValueError as e:
        if "occupancy cells" not in str(e):
            raise
    else:
        raise AssertionError("accepted a one-cell map shift")
    print("35,200 cells, spawn, 13/21 waypoints and one-cell shift control passed")

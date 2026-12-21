"""Static GICP reference for the box-only navigation courses."""

import xml.etree.ElementTree as ET

import numpy as np


def terrain_points(ground, config):
    # The simulator adds three ramp meshes to these courses. Sample their
    # exposed surfaces from the same pre-run dimensions as build_model().
    x, y = ground[:, 0], ground[:, 1]
    start, height = config["ramp-start"], 0.0
    edges = []
    for section in ("gentle", "main", "platform"):
        end = start + config[f"{section}-length"]
        slope = np.tan(np.deg2rad(config.get(f"{section}-deg", 0.0)))
        inside = (
            (x >= start)
            & (x < end)
            & (abs(y - config["ramp-y"]) <= config["ramp-width"] / 2)
        )
        ground[inside, 2] = height + slope * (x[inside] - start)
        top = height + slope * (end - start)
        xx, zz = np.meshgrid(
            np.arange(start, end, 0.05), np.arange(0.0, max(height, top), 0.05)
        )
        mask = zz <= height + slope * (xx - start)
        for sign in (-1, 1):
            side = config["ramp-y"] + sign * config["ramp-width"] / 2
            edges.append(
                np.column_stack((xx[mask], np.full(mask.sum(), side), zz[mask]))
            )
        start, height = end, top
    yy, zz = np.meshgrid(
        np.arange(-config["ramp-width"] / 2, config["ramp-width"] / 2, 0.05),
        np.arange(0.0, height, 0.05),
    )
    edges.append(
        np.column_stack(
            (np.full(yy.size, start), yy.ravel() + config["ramp-y"], zz.ravel())
        )
    )
    return np.vstack([ground, *edges])


def write_scene_map(xml, destination, terrain):
    """Sample the surveyed walls, obstacles and ground, with no robot state."""
    faces = []
    for geom in ET.fromstring(xml).findall("./worldbody/geom"):
        if geom.get("type") != "box" or any(
            key in geom.attrib for key in ("quat", "axisangle", "xyaxes", "zaxis")
        ):
            raise ValueError("GICP course requires upright boxes with Euler yaw")
        center = np.fromstring(geom.attrib["pos"], sep=" ")
        half = np.fromstring(geom.attrib["size"], sep=" ")
        roll, pitch, yaw = np.fromstring(geom.get("euler", "0 0 0"), sep=" ")
        if roll or pitch or len(half) != 3 or len(center) != 3 or min(half) <= 0:
            raise ValueError("Invalid box geometry in GICP course")
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        axes = [np.linspace(-r, r, int(np.ceil(2 * r / 0.05)) + 1) for r in half]
        for axis in range(3):
            grid = axes.copy()
            grid[axis] = [-half[axis], half[axis]]
            points = np.stack(np.meshgrid(*grid), axis=-1).reshape(-1, 3)
            faces.append(points @ rotation.T + center)
    if not faces:
        raise ValueError("No static geometry for GICP")
    walls = np.vstack(faces)
    floor = [np.arange(col.min(), col.max(), 0.05) for col in walls[:, :2].T]
    ground = np.stack(np.meshgrid(*floor, [0.0]), axis=-1).reshape(-1, 3)
    points = np.vstack((walls, terrain_points(ground, terrain))).astype("<f4")
    with destination.open("wb") as stream:
        stream.write(
            (
                "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n"
            ).encode("ascii")
        )
        points.tofile(stream)

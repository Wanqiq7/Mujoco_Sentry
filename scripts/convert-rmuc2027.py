#!/usr/bin/env python3
"""Import RMUC 2027 Unity field assets into the MuJoCo world format."""
from __future__ import annotations
import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np
from rmuc_pcd import generate


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_ply(path: Path):
    with path.open("rb") as stream:
        header = []
        while True:
            line = stream.readline()
            if not line:
                raise ValueError("PLY header is truncated")
            header.append(line)
            if line == b"end_header\n":
                break
        text = b"".join(header).decode("ascii")
        if "format binary_little_endian 1.0" not in text:
            raise ValueError("Expected binary little-endian PLY")

        def count(name):
            for line in text.splitlines():
                fields = line.split()
                if len(fields) == 3 and fields[:2] == ["element", name]:
                    return int(fields[2])
            raise ValueError(f"Missing {name} element")

        vertex_count, face_count = count("vertex"), count("face")
        vertices = np.fromfile(stream, dtype="<f4", count=vertex_count * 3).reshape(
            -1, 3
        )
        face_dtype = np.dtype(
            [("count", "u1"), ("indices", "<i4", (3,)), ("rgb", "u1", (3,))]
        )
        records = np.fromfile(stream, dtype=face_dtype, count=face_count)
        if len(records) != face_count or not np.all(records["count"] == 3):
            raise ValueError("PLY contains non-triangle faces")
        faces = records["indices"]
        if (
            faces.min() < 0
            or faces.max() >= vertex_count
            or not np.isfinite(vertices).all()
        ):
            raise ValueError("Invalid field coordinates or indices")
        return vertices, faces


def cluster(vertices, faces):
    # Weld nearby CAD vertices and remap every triangle, including large decks.
    # Packed keys are unique within this pinned 28 x 16 x 4 m field.
    x, y, z = np.rint(vertices.T / 0.008).astype(np.int64)
    _, first, index = np.unique(
        (x * 10000 + y) * 10000 + z, return_index=True, return_inverse=True
    )
    vertices = vertices[first]
    faces = index.ravel()[faces]
    a, b, c = faces.T
    faces = faces[(a != b) & (a != c) & (b != c)]
    faces = faces[np.unique(np.sort(faces, axis=1), axis=0, return_index=True)[1]]
    a, b, c = vertices[faces].transpose(1, 0, 2)
    return vertices, faces[np.linalg.norm(np.cross(b - a, c - a), axis=1) > 1e-10]


def write_obj(path, vertices, faces):
    used = np.unique(faces.reshape(-1))
    remap = np.full(len(vertices), -1, dtype=np.int64)
    remap[used] = np.arange(len(used))
    with path.open("w") as stream:
        stream.write("# RMUC 2027 field derived from field_geometry_m.ply\n")
        for xyz in vertices[used]:
            stream.write("v %.7g %.7g %.7g\n" % tuple(map(float, xyz)))
        for triangle in remap[faces] + 1:
            stream.write("f %d %d %d\n" % tuple(map(int, triangle)))
    return len(used)


def write_grid(path, v, f):
    # Vertical rays at cell centers. Keep only the uppermost surface.
    a, b, c = v[f].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    h = np.full((300, 560), -1.0)
    for i in np.flatnonzero(abs(n[:, 2]) > 1e-5):
        p, q, r = a[i], b[i], c[i]
        x0, y0 = np.maximum(
            0, np.ceil(np.minimum(np.minimum(p, q), r)[:2] * 20 - 0.5).astype(int)
        )
        x1, y1 = np.minimum(
            [560, 300],
            np.floor(np.maximum(np.maximum(p, q), r)[:2] * 20 - 0.5).astype(int) + 1,
        )
        if x1 <= x0 or y1 <= y0:
            continue
        y, x = np.ogrid[y0:y1, x0:x1]
        dx, dy = (x + 0.5) * 0.05 - p[0], (y + 0.5) * 0.05 - p[1]
        u = (dx * (r[1] - p[1]) - dy * (r[0] - p[0])) / n[i, 2]
        w = (dy * (q[0] - p[0]) - dx * (q[1] - p[1])) / n[i, 2]
        z = p[2] + u * (q[2] - p[2]) + w * (r[2] - p[2])
        sub = h[y0:y1, x0:x1]
        np.maximum(sub, z, out=sub, where=(u >= 0) & (w >= 0) & (u + w <= 1))
    # A continuous ramp and the corrugated road can rise by ~4.5 cm per
    # cell. Detect discontinuities here, not drivability by slope alone.
    occupied = (h < -0.25) | (h > 0.48)
    for axis in (0, 1):
        step = np.abs(np.diff(h, axis=axis)) > 0.055
        if axis == 0:
            occupied[1:] |= step
            occupied[:-1] |= step
        else:
            occupied[:, 1:] |= step
            occupied[:, :-1] |= step
    occupied[[0, -1], :] = True
    occupied[:, [0, -1]] = True
    grid = occupied[::-1].copy()
    mark_structures(grid)
    with path.open("wb") as stream:
        stream.write(b"P5\n560 300\n255\n")
        np.where(grid, 0, 254).astype("u1").tofile(stream)


def mark_structures(grid):
    """Surveyed V1 footprints, in 5 cm PGM pixel edges from the north-west.

    The 2026 convention fills fixed equipment and inaccessible ledges but
    leaves traversable decks white. Do not bake robot inflation into the map.
    """
    from PIL import Image, ImageDraw

    layer = Image.new("1", (560, 300))
    draw = ImageDraw.Draw(layer)
    # Corner equipment, stepped platform and supply station.
    draw.polygon(
        [
            (0, 0),
            (34, 0),
            (34, 27),
            (50, 27),
            (56, 36),
            (56, 0),
            (61, 0),
            (61, 91),
            (57, 96),
            (15, 96),
            (8, 103),
            (0, 103),
        ],
        fill=1,
    )
    draw.rectangle((542, 0, 559, 47), fill=1)
    draw.polygon([(555, 78), (559, 78), (559, 91), (555, 86)], fill=1)
    # Base assembly and the isolated six-sided fort. Its west ramp stalls
    # the production chassis. The surrounding level lane stays open.
    draw.polygon(
        [(32, 140), (48, 131), (65, 140), (65, 159), (48, 168), (32, 159)], fill=1
    )
    draw.polygon(
        [(109, 149), (120, 129), (142, 129), (153, 149), (142, 170), (120, 170)], fill=1
    )
    # Raised shelf and parapet along the side of the central deck.
    draw.polygon(
        [(183, 133), (200, 108), (202, 108), (202, 192), (200, 192), (183, 161)], fill=1
    )
    draw.line([(201, 110), (249, 40), (292, 40)], fill=1, width=3)
    draw.line([(201, 192), (211, 218)], fill=1, width=3)
    draw.polygon(
        [(334, 69), (340, 64), (350, 64), (350, 80), (340, 80), (334, 75)], fill=1
    )
    draw.line([(348, 66), (364, 43)], fill=1, width=3)
    # Low overhead beams remain closed until a folding route is available.
    draw.rectangle((250, 0, 307, 2), fill=1)
    draw.rectangle((250, 19, 307, 22), fill=1)
    draw.rectangle((277, 3, 283, 18), fill=1)
    draw.rectangle((258, 23, 264, 38), fill=1)
    draw.rectangle((363, 42, 383, 48), fill=1)
    # Roadside barriers. Leave the ribbed driving surface above them free.
    draw.rectangle((407, 42, 455, 44), fill=1)
    draw.rectangle((486, 0, 489, 78), fill=1)
    draw.polygon(
        [(423, 79), (433, 76), (489, 76), (489, 78), (447, 78), (434, 85), (424, 85)],
        fill=1,
    )
    # Raised lip at the vertical end of the central platform. The gentler
    # approaches along its diagonal edges remain usable.
    draw.line([(240, 132), (240, 156)], fill=1, width=2)
    # Central rotating mechanism. Exclude its base, not the whole highland.
    draw.polygon(
        [
            (252, 170),
            (253, 161),
            (294, 122),
            (302, 122),
            (308, 129),
            (306, 139),
            (266, 177),
            (258, 177),
        ],
        fill=1,
    )
    mask = np.asarray(layer)
    grid |= mask | mask[::-1, ::-1]
    # At a seam in each corrugated lane one vertical ray hits the slab
    # underneath. The adjacent ribs form one continuous driving surface.
    grid[27:30, 434:437] = False
    grid[270:273, 123:126] = False
    grid |= grid[::-1, ::-1].copy()
    # Close empty interiors and slivers enclosed by the surveyed outlines.
    # Use 4-connectivity so a diagonal corner does not open a passage.
    reachable = Image.fromarray(grid.astype("uint8")).copy()
    if grid[150, 92]:
        raise ValueError("RMUC 2027 spawn is occupied")
    ImageDraw.floodfill(reachable, (92, 150), 2)
    grid[:] = np.asarray(reachable) != 2


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    source, destination = args.source, args.destination
    destination.mkdir(parents=True, exist_ok=True)
    ply = source / "Project/Assets/Field/field_geometry_m.ply"
    if not ply.exists():
        raise SystemExit(f"Missing {ply}")

    digest = sha256(ply)
    if digest != "794d1736e76f3092f08aa268097fc1cfa3e39cd4d6a034b86b19f72229681076":
        raise ValueError("Expected RMUC 2027 V1 field_geometry_m.ply (check Git LFS)")
    vertices, faces = read_ply(ply)
    source_count = len(vertices)
    vertices, selected = cluster(vertices, faces)
    visual = destination / "rmuc_2027.obj"
    vertex_count = write_obj(visual, vertices, selected)
    shutil.copyfile(visual, destination / "rmuc_2027_collision.obj")
    pcd = generate(destination, visual.name)
    write_grid(destination / "rmuc_2027.pgm", vertices, selected)

    for name in (
        "rm2027-map.png",
        "rm2027-map-red.png",
        "rm2027-map-blue.png",
        "rm2027-map-mask.png",
        "rm2027-map-mask-overlay.png",
    ):
        shutil.copyfile(source / "map" / name, destination / name)
    shutil.copyfile(
        source / "Project/Assets/Field/field_geometry.json",
        destination / "field_geometry.json",
    )
    shutil.copyfile(
        source / "reference/field.json", destination / "field_reference.json"
    )
    (destination / "map.yaml").write_text(
        "image: rmuc_2027.pgm\nmode: trinary\nresolution: 0.05\n"
        "origin: [0, 0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
    (destination / "world.yaml").write_text(
        "world: rmuc_2027.xml\n"
        "map: map.yaml\nmap_ready: false\n"
        "source: RMUC2027_V1.0.0.stp via field_geometry_m.ply\n"
        "spawn: {x: 4.6, y: 7.5, z: 0.037, yaw: 0.04}\n"
        "real_spawn: {x: 4.6, y: 7.5, z: 0.037, yaw: 0.04}\nspawn_clearance: 0.0\n"
    )
    (destination / "rmuc_2027.xml").write_text(
        """<mujoco>
  <custom><numeric name="sentry_replace_ground" data="1"/></custom>
  <asset><mesh name="rmuc_2027_surface" file="rmuc_2027.obj"/></asset>
  <worldbody>
    <geom name="rmuc_2027_visual" type="mesh" mesh="rmuc_2027_surface" rgba=".55 .58 .6 1" group="2" contype="0" conaffinity="0"/>
    <flexcomp name="rmuc_2027_collision" type="mesh" dim="2" rigid="true" file="rmuc_2027_collision.obj" radius=".0005" group="3">
      <contact contype="2" conaffinity="1" selfcollide="none" friction=".8 .005 .0001"/>
    </flexcomp>
  </worldbody>
</mujoco>
"""
    )
    (destination / "SOURCE").write_text(
        json.dumps(
            {
                "format": "rmuc-2027-v1",
                "source": "RMUC_2027map_unity",
                "source_file": "Project/Assets/Field/field_geometry_m.ply",
                "source_sha256": digest,
                "vertex_cluster_m": 0.008,
                "source_vertices": source_count,
                "source_triangles": int(len(faces)),
                "derived_triangles": int(len(selected)),
                "derived_vertices": int(vertex_count),
                "map_resources": {"map.pcd": pcd},
                "map_ready": False,
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n"
    )
    print(f"PLY {source_count:,} vertices, {len(faces):,} triangles")
    print(f"OBJ {vertex_count:,} vertices, {len(selected):,} triangles")
    print(f"PCD {pcd['points']:,} points")


if __name__ == "__main__":
    main()

"""Generate the RMUC registration target from the converter's optical triangle OBJ."""
import argparse
import hashlib
import json
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def generate(directory, mesh_name="rmuc_2026.obj"):
    import numpy as np

    mesh = directory / mesh_name
    target = directory / "map.pcd"
    with mesh.open() as stream:
        vertices = np.array([s.split()[1:] for s in stream if s.startswith("v ")], float)
    with mesh.open() as stream:
        faces = np.array([s.split()[1:] for s in stream if s.startswith("f ")], int) - 1
    if faces.shape[1] != 3 or faces.min() < 0 or faces.max() >= len(vertices):
        raise ValueError("Expected triangular OBJ with positive vertex indices")
    a, b, c = vertices[faces].transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    # Keep the original target point count. Sample faces by area so CAD
    # tessellation density does not determine the registration weights.
    count, seed = 1_000_093, 2026
    rng = np.random.Generator(np.random.PCG64(seed))
    i = rng.choice(len(area), size=count, p=area / area.sum())
    uv = rng.random((count, 2))
    outside = uv.sum(axis=1) > 1
    uv[outside] = 1 - uv[outside]
    points = a[i] + uv[:, :1] * (b[i] - a[i]) + uv[:, 1:] * (c[i] - a[i])
    with target.open("wb") as stream:
        stream.write((f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                      f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                      f"POINTS {count}\nDATA binary\n").encode("ascii"))
        points.astype("<f4").tofile(stream)
    return {"source": mesh.name, "source_sha256": digest(mesh), "sha256": digest(target),
            "sampling": "triangle area, uniform barycentric, PCG64", "seed": seed, "points": count}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    source = args.directory / "SOURCE"
    provenance = json.loads(source.read_text())
    resources = provenance["map_resources"]
    mesh_name = "rmuc_2027.obj" if provenance.get("format") == "rmuc-2027-v1" else "rmuc_2026.obj"
    if args.check:
        record = resources["map.pcd"]
        if (record["source"] != mesh_name or
                record["source_sha256"] != digest(args.directory / mesh_name) or
                record["sha256"] != digest(args.directory / "map.pcd")):
            parser.error(f"Stale RMUC map in {args.directory}")
    else:
        resources["map.pcd"] = generate(args.directory, mesh_name)
        source.write_text(json.dumps(provenance, indent=2) + "\n")

"""Rebuild the pinned, locally held course; never modify the supplied bundle."""

import argparse
import filecmp
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import yaml


def check(converter, bundle, assets):
    with tempfile.TemporaryDirectory(prefix="rebuild-rmuc-") as d:
        source = Path(d) / "inputs"
        dest = Path(d) / "rebuilt"
        if any(path.is_symlink() for path in bundle.iterdir()):
            raise ValueError("test needs regular local bundle inputs, not links")
        shutil.copytree(bundle, source, symlinks=True)

        def convert(output, error=None):
            result = subprocess.run(
                [converter, source, output], capture_output=True, text=True, timeout=120
            )
            if error is None:
                result.check_returncode()
            elif not result.returncode or error not in result.stderr:
                raise AssertionError((result.returncode, result.stderr))

        convert(dest)
        convert(dest, "already exists")
        dangling = Path(d) / "dangling"
        dangling.symlink_to(Path(d) / "nonexistent")
        convert(dangling, "already exists")
        if dangling.exists():
            raise AssertionError("wrote through dangling destination")
        for name in (
            "map.yaml",
            "map.pcd",
            "world.yaml",
            "rmuc_2026.pgm",
            "rmuc_2026.obj",
            "rmuc_2026_collision.obj",
            "rmuc_2026.xml",
        ):
            if not filecmp.cmp(dest / name, assets / name, shallow=False):
                raise AssertionError(name)
        rebuilt = json.loads((dest / "SOURCE").read_text())
        installed = json.loads((assets / "SOURCE").read_text())
        if rebuilt["collision_mesh"] != installed["collision_mesh"]:
            raise AssertionError("collision mesh provenance")
        if rebuilt["map_resources"]["map.pcd"] != installed["map_resources"]["map.pcd"]:
            raise AssertionError("optical point cloud provenance")
        manifest = source / "manifest.yaml"
        original = manifest.read_bytes()
        manifest.write_text(yaml.safe_dump(dict(yaml.safe_load(original), units="mm")))
        bad = Path(d) / "must-not-exist"
        convert(bad, "units: metres")
        manifest.write_bytes(original)
        (source / "map.yaml").write_text("origin: [1, 0, 0]")
        convert(bad, "mismatch: map.yaml")
        (source / "map.yaml").rename(source / "missing")
        convert(bad, "missing standalone input")
        if bad.exists():
            raise AssertionError("failed conversion wrote files")
        print(
            "Rebuilt mesh, collision model, map, point cloud and scene settings match byte-for-byte; five negative controls passed."
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("install", type=Path)
    parser.add_argument("bundle", type=Path)
    args = parser.parse_args()
    check(
        args.install / "bin/sentry-convert-rmuc",
        args.bundle,
        args.install / "share/sentry/assets/worlds/rmuc-2026",
    )

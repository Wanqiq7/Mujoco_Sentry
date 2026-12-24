"""Cross-check the installed scene inputs against the RMUC 2026 conventions."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml


WORLDS = Path(__file__).resolve().parents[2] / "assets/worlds"


class FieldTest(unittest.TestCase):
    def test_map_and_spawn(self):
        scene = yaml.safe_load((WORLDS / "scenes.yaml").read_text())["rmuc-2027"]
        xml = WORLDS / scene["file"]
        metadata = yaml.safe_load((xml.parent / "map.yaml").read_text())
        baseline = yaml.safe_load((WORLDS / "rmuc-2026/map.yaml").read_text())
        grid = (xml.parent / metadata.pop("image")).read_bytes()
        baseline.pop("image")
        self.assertEqual(metadata, baseline)
        magic, shape, maximum, data = grid.split(b"\n", 3)
        self.assertEqual((magic, shape, maximum), (b"P5", b"560 300", b"255"))
        self.assertEqual(len(data), 560 * 300)
        self.assertEqual(set(data), {0, 254})
        self.assertEqual(data, data[::-1], "field must have half-turn symmetry")
        # Occupied interiors, parapet, low beam, west ramp and mechanism.
        for col, row in [
            (48, 150),
            (114, 149),
            (131, 150),
            (191, 150),
            (261, 30),
            (280, 150),
            (20, 65),
        ]:
            self.assertEqual(data[row * 560 + col], 0, (col, row))
        # Check continuous routes across the ribs, two ramps and the highland.
        for row in range(6, 37):
            self.assertEqual(data[row * 560 + 405 : row * 560 + 460], bytes([254]) * 55)
        for row in range(25, 95):
            for col in (90, 328):
                self.assertEqual(data[row * 560 + col], 254, (col, row))
        for col in range(220, 335):
            self.assertEqual(data[100 * 560 + col], 254, col)
        spawn = scene["spawn"]
        self.assertEqual(
            spawn, yaml.safe_load((xml.parent / "world.yaml").read_text())["spawn"]
        )
        x, y = (int(spawn[k] / metadata["resolution"]) for k in ("x", "y"))
        for row in range(299 - y - 7, 299 - y + 8):
            self.assertEqual(
                data[row * 560 + x - 7 : row * 560 + x + 8], bytes([254]) * 15
            )
        for row in range(300):
            self.assertEqual(data[560 * row], 0)
            self.assertEqual(data[560 * row + 559], 0)

    def test_contact(self):
        fields = [
            ET.parse(WORLDS / f"rmuc-{year}/rmuc_{year}.xml") for year in (2026, 2027)
        ]
        old, new = (field.find("./worldbody/flexcomp") for field in fields)
        for key in ("type", "dim", "rigid", "radius", "group"):
            self.assertEqual(old.get(key), new.get(key))
        self.assertEqual(old.find("contact").attrib, new.find("contact").attrib)
        folder = WORLDS / "rmuc-2027"
        visual = fields[1].find("./asset/mesh").get("file")
        self.assertEqual(
            (folder / visual).read_bytes(), (folder / new.get("file")).read_bytes()
        )


if __name__ == "__main__":
    unittest.main()

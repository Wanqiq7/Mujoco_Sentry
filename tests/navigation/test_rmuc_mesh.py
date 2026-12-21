"""Verify the checked-in course meshes without the private STL bundle."""

import hashlib
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np


WORLD = Path(__file__).resolve().parents[2] / "assets/worlds/rmuc-2026"


def triangles(path, vertex_count):
    vertices = np.loadtxt(path, usecols=(1, 2, 3), max_rows=vertex_count)
    faces = np.loadtxt(path, usecols=(1, 2, 3), skiprows=vertex_count, dtype=int)
    if faces.min() < 1 or faces.max() > vertex_count:
        raise AssertionError(f"invalid OBJ indices in {path}")
    return vertices[faces - 1]


class RmucMeshTest(unittest.TestCase):
    def test_markings_leave_only_the_support_surface(self):
        source = json.loads((WORLD / "SOURCE").read_text())
        collision = source["collision_mesh"]
        mesh = triangles(WORLD / collision["file"], collision["vertices"])
        lower = mesh[:, :, :2].min(axis=1)
        upper = mesh[:, :, :2].max(axis=1)
        # Surveyed points inside strokes. Check near the ground so overhead
        # structures do not affect the vertical intersection test.
        for name, x, y, ground in (
            ("start line", 4.0986233, 7.2566771, 0.0950858),
            ("slope stripe", 7.3004746, 2.2593862, 0.0975776),
            ("arrow", 16.4656874, 1.5719688, -0.0537736),
            ("hatching", 26.4323324, 3.8155773, 0.1417613),
            ("platform logo", 4.7361905, 11.0233033, 0.4064187),
            ("center outline", 15.7662376, 6.3181559, 0.5000000),
            ("lower_left", 9.9871737, 2.5109261, 0.0430849),
            ("upper_right", 19.1728401, 12.3777609, 0.0430849),
        ):
            with self.subTest(site=name):
                nearby = mesh[((lower <= (x, y)) & (upper >= (x, y))).all(axis=1)]
                hits = []
                for face in nearby:
                    basis = (face[1:, :2] - face[0, :2]).T
                    if abs(np.linalg.det(basis)) < 1e-12:
                        continue
                    u, v = np.linalg.solve(basis, (x, y) - face[0, :2])
                    if min(u, v, 1 - u - v) >= 0:
                        z = (1 - u - v, u, v) @ face[:, 2]
                        if abs(z - ground) < 0.04:
                            hits.append(z)
                self.assertTrue(hits, "missing support surface")
                np.testing.assert_allclose(hits, ground, atol=1e-5, rtol=0)

    def test_only_reviewed_ground_markings_are_visual_only(self):
        scene = ET.parse(WORLD / "rmuc_2026.xml")
        visual = scene.find("./worldbody/geom[@name='rmuc_2026_visual']")
        mesh = scene.find(f"./asset/mesh[@name='{visual.attrib['mesh']}']")
        flex = scene.find("./worldbody/flexcomp[@name='rmuc_2026_collision']")
        self.assertNotEqual(mesh.attrib["file"], flex.attrib["file"])
        self.assertEqual((visual.get("contype"), visual.get("conaffinity")), ("0", "0"))
        self.assertEqual(flex.get("rigid"), "true")
        contact = flex.find("contact")
        self.assertEqual((contact.get("contype"), contact.get("conaffinity")), ("2", "1"))

        source = json.loads((WORLD / "SOURCE").read_text())
        original = WORLD / mesh.attrib["file"]
        self.assertEqual(hashlib.sha256(original.read_bytes()).hexdigest(),
                         "600db1597ad74a4ab2808bd6f8358850a10f5e4a5530c580abdaf526bb0da1f5")
        full = triangles(original, source["vertices"])
        collision = source["collision_mesh"]
        self.assertEqual(flex.attrib["file"], collision["file"])
        physical = triangles(WORLD / flex.attrib["file"], collision["vertices"])
        # The digest pins the independently surveyed set of visual face IDs.
        # Compare coordinates and winding after the collision vertices are renumbered.
        keep = np.ones(len(full), dtype=bool)
        for first, stop in collision["excluded_visual_face_ranges_zero_based_half_open"]:
            keep[first:stop] = False
        removed = np.flatnonzero(~keep).astype("<u4")
        self.assertEqual(hashlib.sha256(removed.tobytes()).hexdigest(),
                         "55427f335b8ad184df706ae68fd43e26debea7ffa1cc2e355c100208ac214ee3")
        self.assertEqual(len(removed), collision["excluded_ground_marking_triangles"])
        self.assertEqual(len(physical), collision["triangles"])
        np.testing.assert_array_equal(physical, full[keep])


if __name__ == "__main__":
    unittest.main()

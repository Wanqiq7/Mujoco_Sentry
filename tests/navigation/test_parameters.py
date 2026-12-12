from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from parameters import compare, flatten, resource


class AuditTest(unittest.TestCase):
    def test_strict(self):
        expected = flatten(
            {"controller": {"ros__parameters": {"mpc": {"x": 0.1}, "y": 1}}}
        )
        self.assertEqual(
            set(expected),
            {"controller.ros__parameters.mpc.x", "controller.ros__parameters.y"},
        )
        self.assertEqual(
            {r["category"] for r in compare(expected, expected)}, {"same-input"}
        )
        for change, kind in [
            ({"mpc": {"x": 0.2}, "y": 1}, "unauthorized"),
            ({"y": 1}, "missing"),
            ({"y": True}, "type"),
            ({"z": 2}, "extra"),
        ]:
            other = flatten({"controller": {"ros__parameters": change}})
            self.assertIn(kind, {r["category"] for r in compare(expected, other)})
        with self.assertRaises(ValueError):
            flatten({"x.y": 1, "x": {"y": 1}})
        with self.assertRaises(ValueError):
            compare({}, {})

    def test_wrong_prefix(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            p = root / "install/p/share/p"
            p.mkdir(parents=True)
            foreign = root / "other/install/p/share/p"
            foreign.mkdir(parents=True)
            (foreign / "x").touch()
            (p / "x").symlink_to(foreign / "x")
            with self.assertRaises(ValueError):
                resource(root / "install", "p", "x")

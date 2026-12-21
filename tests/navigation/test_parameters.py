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

    def test_imu_override(self):
        from parameters import launch_literal

        with TemporaryDirectory() as temp:
            path = Path(temp) / "launch.py"
            path.write_text(
                'f(launch_arguments={"pointlio_imu_topic": "other/imu"}.items())'
            )
            self.assertEqual(launch_literal(path, "pointlio_imu_topic"), "other/imu")
            path.write_text('# "pointlio_imu_topic": "other/imu"')
            with self.assertRaises(ValueError):
                launch_literal(path, "pointlio_imu_topic")

    def test_only_explicit_deadzone_is_an_experiment(self):
        from parameters import DEADZONE

        formal = {DEADZONE: 0.1, "other": 0.1}
        current = {DEADZONE: 0.02, "other": 0.02}
        self.assertEqual(
            {r["category"] for r in compare(formal, current)}, {"unauthorized"}
        )
        result = {r["field"]: r["category"] for r in compare(formal, current, 0.02)}
        self.assertEqual(result, {DEADZONE: "experiment", "other": "unauthorized"})
        with self.assertRaises(ValueError):
            compare(formal, current, float("nan"))

    def test_executor_environment_paths_do_not_hide_controller_changes(self):
        formal = flatten({"nav_executor": {"ros__parameters": {
            "prior_map": {"yaml_filename": "formal.yaml"},
            "controller": {"performance": {"mpc_csv_path": "formal.csv"}, "gain": 1.0},
        }}})
        current = {**formal,
                   "nav_executor.ros__parameters.prior_map.yaml_filename": "session.yaml",
                   "nav_executor.ros__parameters.controller.performance.mpc_csv_path": "session.csv",
                   "nav_executor.ros__parameters.controller.gain": 2.0}
        rows = {row["field"]: row["category"] for row in compare(formal, current)}
        self.assertEqual(rows["nav_executor.ros__parameters.prior_map.yaml_filename"], "environment")
        self.assertEqual(rows["nav_executor.ros__parameters.controller.performance.mpc_csv_path"], "environment")
        self.assertEqual(rows["nav_executor.ros__parameters.controller.gain"], "unauthorized")

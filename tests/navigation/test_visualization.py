"""RViz session settings must come from the navigation install, not the old simulator."""

from copy import deepcopy
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from sentry_integration.visualization import navigation_view, sensor_view


class NavigationViewTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.share = self.root / "installed navi2"
        self.template = self.share / "config/our.rviz"
        self.template.parent.mkdir(parents=True)
        self.base = {
            "Panels": [{"Class": "rviz_common/Views"},
                       {"Class": "nav2_rviz_plugins/Navigation 2", "Name": "Navigation 2"}],
            "Window Geometry": {"Width": 1717, "QMainWindow State": "1234ab",
                                "Navigation 2": {"collapsed": False}},
            "Visualization Manager": {
                "Global Options": {"Fixed Frame": "map", "Frame Rate": 30},
                "Tools": [{"Class": "nav2_rviz_plugins/GoalTool"}],
                "Views": {"Current": {"Focal Point": {"X": 12, "Y": 7, "Z": -10}}},
                "Displays": [
                    {
                        "Class": "rviz_default_plugins/Map",
                        "Topic": {
                            "Value": "/map",
                            "Durability Policy": "Transient Local",
                        },
                    },
                    {
                        "Class": "rviz_common/Group",
                        "Name": "Controller",
                        "Displays": [],
                    },
                    {
                        "Class": "rviz_default_plugins/MarkerArray",
                        "Enabled": True,
                        "Topic": {"Value": "/sentry/convoy/plan"},
                    },
                    {
                        "Class": "rviz_default_plugins/PointCloud2",
                        "Enabled": False,
                        "Topic": {"Value": "/other"},
                    },
                    {
                        "Class": "rviz_default_plugins/PointCloud2",
                        "Enabled": False,
                        "Value": False,
                        "Topic": {
                            "Value": "/cloud_registered_full",
                            "Reliability Policy": "Best Effort",
                        },
                    },
                ],
            },
        }
        self.template.write_text(yaml.safe_dump(self.base))

    def render(self, view, epoch="run"):
        out = self.root / epoch
        out.mkdir()
        return yaml.safe_load(view.write(out).read_text())

    def test_rmuc_keeps_full_layout_and_enables_only_registered_cloud(self):
        view = navigation_view(self.share, "rmuc-2026")
        expected = deepcopy(self.base)
        expected["Visualization Manager"]["Displays"][-1].update(
            Enabled=True, Value=True
        )
        expected["Visualization Manager"]["Tools"][0] = {
            "Class": "sentry_rviz/NavigationGoal",
        }
        expected["Panels"][-1] = {"Class": "sentry_rviz/NavigationPanel", "Name": "Sentry Navigation"}
        expected["Window Geometry"] = {"Width": 1717}
        expected["Visualization Manager"]["Displays"][1]["Name"] = "MPC Controller"
        self.assertEqual(self.render(view), expected)
        self.assertEqual(yaml.safe_load(self.template.read_text()), self.base)

    @patch.dict("os.environ", {"SENTRY_CONVOY_VIEW": "1"})
    def test_convoy_view_follows_localization_without_duplicating_tracks(self):
        view = self.render(navigation_view(self.share, "rmuc-2026"))
        manager = view["Visualization Manager"]
        self.assertEqual(manager["Views"]["Current"]["Target Frame"], "base_link")
        displays = [
            display for display in manager["Displays"]
            if display.get("Topic", {}).get("Value", "").startswith("/sentry/convoy/")
        ]
        self.assertEqual(
            [(d["Class"], d["Topic"]["Value"]) for d in displays],
            [
                ("rviz_default_plugins/MarkerArray", "/sentry/convoy/plan"),
                ("rviz_default_plugins/Path", "/sentry/convoy/driven"),
            ],
        )
        self.assertEqual(yaml.safe_load(self.template.read_text()), self.base)

    def test_slalom_has_editor_and_frozen_waypoints_after_reset(self):
        route = self.share / "maps/slalom/waypoints.csv"
        route.parent.mkdir(parents=True)
        route.write_bytes(b"id,pose_x,pose_y\n0,2,1\n")
        view = navigation_view(self.share, "slalom")
        self.template.write_text("changed: true")
        route.write_bytes(b"changed")
        for epoch in ("run", "epoch-001"):
            config = self.render(view, epoch)
            manager = config["Visualization Manager"]
            self.assertEqual(
                manager["Views"]["Current"]["Focal Point"],
                {"X": 5.5, "Y": 4.0, "Z": -10},
            )
            self.assertEqual(
                config["Panels"][-1]["Class"], "waypoint_editor/WaypointEditorPanel"
            )
            tools = {item["Class"]: item for item in manager["Tools"]}
            self.assertIn("rviz_default_plugins/Interact", tools)
            csv = Path(tools["waypoint_editor/WaypointEditorTool"]["Waypoint File"])
            self.assertEqual(csv.parent, self.root / epoch)
            self.assertEqual(csv.read_bytes(), b"id,pose_x,pose_y\n0,2,1\n")
            markers = {d.get("Name"): d for d in manager["Displays"]}
            self.assertEqual(
                markers["Editable waypoints"]["Interactive Markers Namespace"],
                "/interactive_marker_server",
            )
            self.assertEqual(
                markers["Waypoint order"]["Topic"]["Value"], "/waypoint_line"
            )

    def test_bad_profile_is_not_silently_replaced(self):
        self.template.write_text("Visualization Manager: {}")
        with self.assertRaisesRegex(RuntimeError, "our.rviz"):
            navigation_view(self.share, "rmuc-2026")

    def test_legacy_controls_are_removed_across_reset_epochs(self):
        tools = self.base["Visualization Manager"]["Tools"]
        tools[:] = [
            {"Class": "rviz_default_plugins/MoveCamera"},
            {"Class": "nav2_rviz_plugins/GoalTool"},
            {"Class": "rviz_default_plugins/SetGoal", "Topic": {"Value": "/goal_pose"}},
            {"Class": "rviz_default_plugins/Select"},
        ]
        self.template.write_text(yaml.safe_dump(self.base))
        view = navigation_view(self.share, "rmuc-2026")
        for epoch in ("run", "epoch-001"):
            rendered = self.render(view, epoch)["Visualization Manager"]["Tools"]
            self.assertEqual([tool["Class"] for tool in rendered], [
                "rviz_default_plugins/MoveCamera",
                "sentry_rviz/NavigationGoal",
                "rviz_default_plugins/Select",
            ])
            self.assertNotIn("nav2_rviz_plugins/", yaml.safe_dump(view.config))
            self.assertEqual(sum(p["Class"] == "sentry_rviz/NavigationPanel"
                                 for p in view.config["Panels"]), 1)
        self.assertEqual(yaml.safe_load(self.template.read_text()), self.base)

    def test_controls_are_added_when_missing_and_migration_is_idempotent(self):
        self.base["Visualization Manager"].pop("Tools")
        self.template.write_text(yaml.safe_dump(self.base))
        first = self.render(navigation_view(self.share, "rmuc-2026"))
        self.assertEqual(first["Visualization Manager"]["Tools"],
                         [{"Class": "sentry_rviz/NavigationGoal"}])
        self.template.write_text(yaml.safe_dump(first))
        self.assertEqual(self.render(navigation_view(self.share, "rmuc-2026"), "again"), first)

    def test_light_view_needs_no_navigation_share(self):
        config = self.render(sensor_view())
        self.assertNotIn("nav2_rviz_plugins/", yaml.safe_dump(config))
        self.assertNotIn("sentry_rviz/NavigationPanel", yaml.safe_dump(config))
        self.assertEqual([t["Class"] for t in config["Visualization Manager"]["Tools"]],
                         ["rviz_default_plugins/MoveCamera", "rviz_default_plugins/Select"])

    def test_retired_nav2_server_displays_are_removed_recursively(self):
        group = self.base["Visualization Manager"]["Displays"][1]
        group["Displays"] = [
            {"Class": "rviz_default_plugins/Map", "Topic": {"Value": "/global_costmap/costmap"}},
            {"Class": "rviz_default_plugins/Map", "Topic": {"Value": "/local_costmap/costmap"}},
            {"Class": "rviz_default_plugins/Path", "Topic": {"Value": "/plan"}},
            {"Class": "rviz_default_plugins/Path", "Topic": {"Value": "/mpc_predict_path"}},
        ]
        self.template.write_text(yaml.safe_dump(self.base))
        result = self.render(navigation_view(self.share, "rmuc-2026"))
        topics = [d["Topic"]["Value"] for d in result["Visualization Manager"]["Displays"][1]["Displays"]]
        self.assertEqual(topics, ["/global_costmap/costmap", "/mpc_predict_path"])

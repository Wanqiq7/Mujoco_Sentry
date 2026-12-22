from copy import deepcopy
from pathlib import Path
import sys
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros"))
from sentry_integration.navigation_config import apply_rmuc_route, executor_parameters


class ExecutorProfileTest(unittest.TestCase):
    def setUp(self):
        self.profile = {"nav_executor": {"ros__parameters": {
            "controller": {"frequency": 100}, "planner": {"enabled": True},
            "prior_map": {"yaml_filename": "map.yaml"},
        }}}

    def test_current_profile_is_read_without_mutation(self):
        original = deepcopy(self.profile)
        self.assertIs(executor_parameters(self.profile), self.profile["nav_executor"]["ros__parameters"])
        self.assertEqual(self.profile, original)

    def test_old_or_mixed_profiles_are_rejected(self):
        for name in ("planner_server", "controller_server", "bt_navigator", "behavior_server",
                     "map_server", "lifecycle_manager_navigation", "global_costmap", "local_costmap"):
            for profile in ({name: {"ros__parameters": {}}}, {**self.profile, name: {}}):
                with self.subTest(name=name), self.assertRaisesRegex(RuntimeError, "retired server sections"):
                    executor_parameters(profile, "fixture.yaml")

    def test_incomplete_profiles_are_rejected(self):
        for profile in (None, [], {}, {"nav_executor": {}},
                        {"nav_executor": {"ros__parameters": {"controller": []}}}):
            with self.subTest(profile=profile), self.assertRaisesRegex(RuntimeError, "nav_executor profile"):
                executor_parameters(profile)


class TunnelTimeTest(unittest.TestCase):
    def setUp(self):
        self.route = {
            "profile": "tunnel-time-v1", "cost_scaling_factor": 6.0, "resolution": 0.05,
            **yaml.safe_load(Path(__file__).with_name("route_study").joinpath("timing.yaml").read_text()),
        }
        self.nav = {
            "prior_map": {"cost_scaling_factor": 10.5, "footprint_padding": 0.02},
            "planner": {
                "rog_map": {"projection": {"obstacle_hold_time": 1.5}},
                "smac_2d": {"use_esdf_cost": True},
                "minco_optimizer": {"collision_dist": 0.321},
            },
        }

    def test_time_profile_preserves_clearance_and_obstacle_memory(self):
        apply_rmuc_route(self.nav, self.route)
        planner = self.nav["planner"]
        self.assertEqual(self.nav["prior_map"], {"cost_scaling_factor": 6.0, "footprint_padding": 0.02})
        self.assertEqual(planner["rog_map"], {
            "resolution": 0.05, "inflation_resolution": 0.05, "projection": {"obstacle_hold_time": 1.5},
        })
        self.assertEqual(planner["smac_2d"], {
            "use_esdf_cost": True, "route_model": "time", "cruise_mps": 1.5,
            "passages": self.route["passages"],
        })
        self.assertEqual(planner["minco_optimizer"]["collision_dist"], 0.321)

    def test_invalid_profile_is_rejected_without_partial_changes(self):
        original = deepcopy(self.nav)
        for delta in ({"resolution": 0.04}, {"cruise_mps": True}, {"cruise_mps": 0},
                      {"cost_scaling_factor": float("inf")}, {"passages": [0.0]},
                      {"passages": [0, 1, 2, 3, -1, 0] * 4}, {"collision_dist": 0.2}):
            with self.subTest(delta=delta), self.assertRaises(RuntimeError):
                apply_rmuc_route(self.nav, {**self.route, **delta})
            self.assertEqual(self.nav, original)

    def test_optional_registration_is_isolated_and_strict(self):
        registration = dict(target_voxel_resolution=0.05, source_voxel_resolution=0.15, plane_knn=10)
        original = deepcopy(self.nav)
        for delta in ({"plane_knn": 3}, {"plane_knn": 5.5}, {"target_voxel_resolution": False},
                      {"source_voxel_resolution": float("nan")}, {"max_rmse": 0.3}):
            with self.subTest(delta=delta), self.assertRaises(RuntimeError):
                apply_rmuc_route(self.nav, {**self.route, "registration": {**registration, **delta}})
            self.assertEqual(self.nav, original)
        apply_rmuc_route(self.nav, {**self.route, "registration": registration})
        apply_rmuc_route(original, self.route)
        self.assertEqual(self.nav, original)

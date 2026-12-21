"""Build real launch descriptions without starting nodes or touching hardware."""

import base64
import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import GroupAction, IncludeLaunchDescription
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from launch.substitutions import TextSubstitution

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros"))
from sentry_sim_runtime.interfaces import (
    PUBLIC_NAVIGATION_ACTION, EXECUTOR_NAVIGATION_ACTION, HANDOVER_NAVIGATION_ACTION,
)


def check_scene_cloud(path, world):
    _, data = path.read_bytes().split(b"DATA binary\n", 1)
    points = np.frombuffer(data, dtype="<f4").reshape(-1, 3)
    # The default plateau follows two metres at 3 degrees and three at 12.
    height = 2 * np.tan(np.deg2rad(3)) + 3 * np.tan(np.deg2rad(12))
    assert np.any(np.all(np.isclose(points, [7., .5, height], atol=1e-5), axis=1)), world
    if world == "slalom":
        # East corner of the first 45-degree turn marker.
        assert np.any(np.all(np.isclose(points, [8.275, 1.975, .9], atol=1e-5), axis=1))
    else:
        assert np.any(np.all(np.isclose(points, [1., 2.45, 1.65], atol=1e-5), axis=1))


def main():
    spec = importlib.util.spec_from_file_location("simulation_launch", ROOT / "ros/navigation.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    share = Path(get_package_share_directory("navi2"))
    templates = {"sentry1.yaml": (share / "params/sentry1.yaml").read_text()}
    for name, path in {
        "gicp_sim.yaml": ROOT / "ros/config/gicp_sim.yaml",
        "map.yaml": ROOT / "assets/worlds/rmuc-2026/map.yaml",
        "world.yaml": ROOT / "assets/worlds/rmuc-2026/world.yaml",
    }.items():
        templates[name] = path.read_text()

    templates["terrain"] = yaml.safe_load((ROOT / "config/simulation.yaml").read_text())

    def walk(entities):
        for entity in entities:
            yield entity
            if isinstance(entity, GroupAction):
                yield from walk(entity.get_sub_entities())

    count = 0
    for world, phase in (("simple", "lio"), ("simple", "navigation"), ("simple", "full"), ("simple-tunnel", "full"),
                         ("rmuc-2026", "navigation"), ("rmuc-2026", "full"), ("slalom", "navigation")):
        for gamepad in (False, True):
            with TemporaryDirectory() as directory:
                output = Path(directory)
                contract = {"reference_urdf": str(ROOT / "assets/cad/robot.urdf"),
                            "blind_center": [0., 0., 0.]}
                if world != "rmuc-2026":
                    templates["scene.xml"] = (ROOT / "assets/worlds" / f"{world}.xml").read_text()
                if world == "slalom":
                    maps = share / "maps/slalom"
                    templates["slalom.yaml"] = (maps / "slalom.yaml").read_text()
                    templates["slalom.pgm"] = base64.b64encode((maps / "slalom.pgm").read_bytes()).decode()
                (output / "sensor-contract.yaml").write_text(yaml.safe_dump(contract))
                description = module.build(output, phase, world, templates, gamepad)
                actions = list(walk(description.entities))
                nodes = [a for a in actions if isinstance(a, Node)]
                static_edges = []
                for node in nodes:
                    args = [sub.text for arg in node.cmd for sub in arg if isinstance(sub, TextSubstitution)]
                    if "--frame-id" in args:
                        static_edges.append((args[args.index("--frame-id")+1], args[args.index("--child-frame-id")+1]))
                assert static_edges.count(("body", "mid360_imu")) == 1
                assert static_edges.count(("body", "mid360")) == 1
                assert all(child != "camera_init" for _, child in static_edges)
                if phase != "lio" or world == "rmuc-2026":
                    assert static_edges.count(("map", "pcd_map")) == 1
                    assert sum(n.node_package == "icp_relocalization" for n in nodes) == 1
                    params = yaml.safe_load((output / "gicp.yaml").read_text())
                    gicp = params["gicp_relocalization_node"]["ros__parameters"]
                    assert gicp["require_convergence_before_tf"]
                    assert gicp["odom_frame"] == "camera_init" and gicp["map_frame"] == "pcd_map"
                    target = Path(gicp["target_pcd_file"])
                    assert target.stat().st_size > 10000
                    if world != "rmuc-2026":
                        check_scene_cloud(target, world)
                assert all(not (a.node_package or "").startswith("nav2_") for a in nodes)
                includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
                if phase == "lio":
                    assert not includes and not (output / "navigation.yaml").exists()
                else:
                    assert len(includes) == 1
                    arguments = dict(includes[0].launch_arguments)
                    assert set(arguments) == {"use_sim_time", "map", "autostart", "params_file"}
                    assert arguments["autostart"] == "true"
                    command_literals = [sub.text for node in nodes for arg in node.cmd
                                        for sub in arg if isinstance(sub, TextSubstitution)]
                    assert not any("mujoco_readiness" in arg for arg in command_literals)
                    assert set(yaml.safe_load((output / "navigation.yaml").read_text())) == {"nav_executor"}
                    # Inspect the normalized ROS launch parameter objects, not a
                    # second implementation of the phase/handover routing.
                    controls, passage = [], []
                    for node in nodes:
                        for params in evaluate_parameters(LaunchContext(), node._Node__parameters):
                            if not isinstance(params, dict):
                                continue
                            assert not {"clearance_rectangles", "require_posture", "gimbal_status_topic",
                                        "command_timeout", "navigation_start"}.intersection(params)
                            if "executor_action" in params:
                                controls.append(params["executor_action"])
                            if "tunnel_passage" in params:
                                passage.append(params["tunnel_passage"])
                    expected = (EXECUTOR_NAVIGATION_ACTION if phase == "full" else
                                HANDOVER_NAVIGATION_ACTION if gamepad else PUBLIC_NAVIGATION_ACTION)
                    assert controls == [expected], (world, phase, gamepad, controls)
                    assert passage == [phase == "full"]
                count += 1
    print(f"PASS: {count} real launch variants; custom executor only, no retired servers/composition knobs; feedback routing verified")


if __name__ == "__main__":
    main()

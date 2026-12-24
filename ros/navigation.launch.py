"""MuJoCo-owned launch: installed consumers, no Gazebo or hardware drivers."""

import base64
import json
import os
from pathlib import Path
import sys
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    EmitEvent,
    GroupAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer, Node, SetUseSimTime, SetRemap
from launch_ros.descriptions import ComposableNode
from sentry_integration.navigation_config import executor_parameters
from sentry_integration.scene_map import write_scene_map
from sentry_sim_runtime.interfaces import (
    PUBLIC_NAVIGATION_ACTION, EXECUTOR_NAVIGATION_ACTION, HANDOVER_NAVIGATION_ACTION,
)


def transform(parent, child, xyz=(0.0, 0.0, 0.0), yaw=0.0):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x",
            str(xyz[0]),
            "--y",
            str(xyz[1]),
            "--z",
            str(xyz[2]),
            "--yaw",
            str(yaw),
            "--frame-id",
            parent,
            "--child-frame-id",
            child,
        ],
        parameters=[{"use_sim_time": True}],
    )


def stop_on_unexpected_exit(reason):
    def on_exit(_event, context):
        return [] if context.is_shutdown else [EmitEvent(event=Shutdown(reason=reason))]

    return on_exit


def installed_executable(name):
    launch = Path(__file__).resolve()
    installed = launch.parents[3] / "libexec" / name
    if installed.is_file():
        return str(installed)
    return str(launch.parents[1] / "dist/sentry/libexec" / name)


def build(output, phase, world, templates, gamepad=False):
    contract = yaml.safe_load((output / "sensor-contract.yaml").read_text())
    assets = Path(contract["reference_urdf"]).parent.parent
    lio = ComposableNode(
        package="point_lio",
        plugin="point_lio::LaserMappingNode",
        name="laserMapping",
        parameters=[str(output / "point-lio.yaml")],
        extra_arguments=[{"use_intra_process_comms": True}],
    )
    actions = [
        SetUseSimTime(True),
        transform("body", "mid360_imu"),
        transform("body", "mid360"),
    ]
    rmuc = world in ("rmuc-2026", "rmuc-2027")
    # No surveyed folding passages for 2027. Keep direct navigation action routing.
    use_tunnels = phase == "full" and world != "rmuc-2027"
    if rmuc:
        resource = assets / "worlds" / world
        map_file = output / "map.yaml"
        metadata = yaml.safe_load(templates["map.yaml"])
        metadata["image"] = str(resource / metadata["image"])
        map_file.write_text(yaml.safe_dump(metadata))
        target = resource / "map.pcd"
    elif phase in ("navigation", "full"):
        map_file = output / "map.yaml"
        if world == "slalom":
            metadata = yaml.safe_load(templates["slalom.yaml"])
            if metadata["image"] != "slalom.pgm" or metadata["origin"] != [0, 0, 0] or metadata["resolution"] != 0.05:
                raise ValueError("Installed slalom map does not match the MuJoCo scene")
            (output / "map.pgm").write_bytes(base64.b64decode(templates["slalom.pgm"], validate=True))
            metadata["image"] = str(output / "map.pgm")
            map_file.write_text(yaml.safe_dump(metadata))
        else:
            create_simple_map(output)
        target = output / "scene.pcd"
        write_scene_map(templates["scene.xml"], target, templates["terrain"])
    if rmuc or phase in ("navigation", "full"):
        params = yaml.safe_load(templates["gicp_sim.yaml"])
        gicp = params["gicp_relocalization_node"]["ros__parameters"]
        # Only field priors configured before the run may constrain GICP.
        # The simulated spawn pose is unavailable to the robot.
        gicp.update(
            target_pcd_file=str(target),
            require_convergence_before_tf=True,
            enable_continuous_relocalization=True,
            timeout_seconds=30.0,
        )
        if not rmuc:
            # Let the first scans cover several directions before accepting a
            # global match in compact courses with repeated wall geometry.
            gicp["recovery"].update(source_min_frames=4, source_max_frames=6, init_confirm_windows=3)
        side = os.environ.get("SENTRY_RMUC_START_SIDE", templates.get("rmuc_start_side"))
        half = 14.0 if world == "rmuc-2027" else 14.6
        if rmuc and side == "left":
            gicp["recovery"]["cold_start_region_bounds"] = [0.0, half, -1.0, 16.0]
        elif rmuc and side == "right":
            gicp["recovery"]["cold_start_region_bounds"] = [half, 2 * half, -1.0, 16.0]
        gicp["results"] = {"enable": True, "path": str(output / "gicp-results.csv")}
        parameters = output / "gicp.yaml"
        parameters.write_text(yaml.safe_dump(params))
        localization = Node(
            package="icp_relocalization",
            executable="gicp_node",
            name="gicp_relocalization_node",
            parameters=[str(parameters)],
            output="screen",
        )
        actions += [
            transform("map", "pcd_map"),
            localization,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=localization,
                    on_exit=stop_on_unexpected_exit("GICP process exited"),
                )
            ),
        ]
    parameters = output / "point-lio.yaml"
    if phase in ("navigation", "full"):
        share = Path(get_package_share_directory("navi2"))
        params = yaml.safe_load(templates["sentry1.yaml"])
        nav_params = executor_parameters(params, "sentry1.yaml")

        def configure(value):
            if isinstance(value, dict):
                for key, child in value.items():
                    if key == "ros__parameters":
                        child["use_sim_time"] = True
                    if key == "robot_base_frame":
                        value[key] = "base_link"
                    configure(child)

        configure(params)
        from sentry_sim_runtime.real_robot import configure_navigation

        configure_navigation(
            params,
            {
                "navigation_radius": 0.321,
                "chassis_radius": 0.321,
                "body_to_base": contract["blind_center"],
                "robot_height": 0.35,
            },
        )
        controller = nav_params["controller"]
        planner = nav_params["planner"]
        if world == "rmuc-2026" and os.environ.get("SENTRY_RMUC_AVOIDANCE") == "full":
            planner["minco_optimizer"].update(max_velocity=1.25, max_acceleration=1.8)
            planner["rog_map"]["projection"]["foreground"].update(
                prior_dilate_cells=6, min_height_above_ground=0.15
            )
            nav_params["prior_map"].pop("footprint")
            nav_params["prior_map"].update(robot_radius=0.321, footprint_padding=0.0)
            planner.setdefault("dynamic_avoidance", {}).update(
                mode="full", trace=True, calibration_profile="mujoco_flat_v1",
                response_sec=0.20, deceleration=2.7, speed_limit=1.5, visible_range=3.0,
                horizon_sec=1.5, target_radius=0.36,
            )
        nav_params["prior_map"]["yaml_filename"] = str(map_file)
        if world == "slalom":
            nav_params["waypoint_pass_radius"] = 0.50
            nav_params["goal_checker"]["yaw_goal_tolerance"] = 3.141592653589793
            controller.update(
                deadzone_speed_threshold=0.04,
                omega_min=0.0,
                omega_max=0.0,
                use_small_gyro_mode=False,
            )
            planner["minco_optimizer"]["enable_yaw_opt"] = False
        # The hardware profile's 0.1 m/s output deadband traps the small
        # startup commands of long RMUC trajectories at rest. The simulator
        # has no motor deadband; retain the controller's default 0.02 m/s
        # noise threshold so the reference can advance from its first point.
        if world != "slalom":
            controller["deadzone_speed_threshold"] = 0.02
        controller["performance"].update(
            detailed_csv_enable=True,
            mpc_csv_path=str(output / "mpc.csv"),
            run_id=output.name,
            scenario=world,
            variant="mujoco",
        )
        planner["rog_map"]["projection"]["prior_map"]["yaml_path"] = str(map_file)
        parameters = output / "navigation.yaml"
        parameters.write_text(yaml.safe_dump(params))
        navigation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/navigation_launch.py")),
            launch_arguments={
                "use_sim_time": "true",
                "map": str(map_file),
                "autostart": "true",
                "params_file": str(parameters),
            }.items(),
        )
        if use_tunnels:
            navigation = GroupAction(
                [
                    SetRemap(
                        src=PUBLIC_NAVIGATION_ACTION,
                        dst=EXECUTOR_NAVIGATION_ACTION,
                    ),
                    navigation,
                ]
            )
            world_config = (
                yaml.safe_load(templates["world.yaml"])
                if world == "rmuc-2026"
                else {
                    "tunnel_passage_speed": 0.25,
                    "autonomous_tunnel": {
                        "simple": {
                            "west_entry": 0.1,
                            "west_clear": 0.5,
                            "roof_west": 1.0,
                            "roof_east": 2.0,
                            "east_clear": 2.5,
                            "east_entry": 2.9,
                            "south": -2.4,
                            "north": -1.5,
                        }
                    },
                }
            )
            tunnels = world_config["autonomous_tunnel"]
            tunnel_parameters = {
                "use_sim_time": True,
                "tunnel_names": list(tunnels),
                "tunnel_passage_speed": world_config["tunnel_passage_speed"],
                "tunnel_recovery_max_speed": world_config.get(
                    "tunnel_recovery_max_speed", world_config["tunnel_passage_speed"]
                ),
            }
            for name, tunnel in tunnels.items():
                along_y = tunnel.get("axis") == "y"
                fields = (
                    (
                        "south_entry",
                        "north_entry",
                        "south_clear",
                        "north_clear",
                        "roof_south",
                        "roof_north",
                        "west",
                        "east",
                    )
                    if along_y
                    else (
                        "west_entry",
                        "east_entry",
                        "west_clear",
                        "east_clear",
                        "roof_west",
                        "roof_east",
                        "south",
                        "north",
                    )
                )
                tunnel_parameters[f"tunnels.{name}.geometry"] = [
                    float(tunnel[k]) for k in fields
                ]
                tunnel_parameters[f"tunnels.{name}.along_y"] = along_y
                tunnel_parameters[f"tunnels.{name}.heading_offsets"] = tunnel.get(
                    "heading_offsets", [0.0, 0.0]
                )
            tunnel_executable = installed_executable("sentry-tunnel-navigation")
            tunnel_arguments = []
            if os.environ.get("SENTRY_ROUTE_STUDY_PYTHON") == "1":
                tunnel_executable = sys.executable
                tunnel_arguments = [str(Path(__file__).with_name("mujoco_tunnel_navigation.py"))]
            else:
                tunnel_parameters["tunnel_time"] = templates.get("rmuc_navigation") == "tunnel-time-v1"
            actions.append(Node(
                executable=tunnel_executable,
                arguments=tunnel_arguments,
                parameters=[tunnel_parameters],
                remappings=[(PUBLIC_NAVIGATION_ACTION, HANDOVER_NAVIGATION_ACTION)] if gamepad else [],
                output="screen",
            ))
        if gamepad:
            if not use_tunnels:
                navigation = GroupAction([
                    SetRemap(src=PUBLIC_NAVIGATION_ACTION, dst=HANDOVER_NAVIGATION_ACTION),
                    navigation,
                ])
            actions.append(Node(
                executable=sys.executable,
                arguments=[str(Path(__file__).with_name("gamepad_navigation.py"))],
                parameters=[{"use_sim_time": True}],
                output="screen",
            ))
        actions += [
            Node(
                executable=sys.executable,
                arguments=[str(Path(__file__).with_name("navigation_control.py"))],
                parameters=[{"use_sim_time": True, "executor_action": (
                    EXECUTOR_NAVIGATION_ACTION if use_tunnels else
                    HANDOVER_NAVIGATION_ACTION if gamepad else PUBLIC_NAVIGATION_ACTION
                )}],
                output="screen",
            ),
            Node(
                executable=sys.executable,
                arguments=[str(Path(__file__).with_name("mujoco_cmd_adapter.py"))],
                parameters=[
                    {
                        "use_sim_time": True,
                        "input_frame": "camera_init",
                        "predict_body_yaw": True,
                        "output_topic": "/sim/gamepad/backend_velocity" if gamepad else "/sim/cmd_vel",
                        "tunnel_passage": use_tunnels,
                    }
                ],
                output="screen",
            ),
            navigation,
        ]
    container = ComposableNodeContainer(
        name="livox_pointlio_container",
        namespace="",
        package=None,
        executable=installed_executable("simulation_container"),
        output="screen",
        arguments=["--ros-args", "--params-file", str(parameters)],
        composable_node_descriptions=[lio],
    )
    actions.insert(1, container)
    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=container,
                on_exit=stop_on_unexpected_exit("Localization container exited"),
            )
        )
    )
    return LaunchDescription(actions)


def create_simple_map(output):
    width, height, resolution = 260, 120, 0.05
    pixels = bytearray([254]) * (width * height)
    for y in range(height):
        wy = -3 + (height - y - 0.5) * resolution
        for x in range(width):
            wx = -3.5 + (x + 0.5) * resolution
            if wx < -2.95 or wx > 8.95 or wy < -2.45 or wy > 2.45:
                pixels[y * width + x] = 0
    (output / "map.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + pixels)
    (output / "map.yaml").write_text(
        yaml.safe_dump(
            {
                "image": "map.pgm",
                "mode": "trinary",
                "resolution": resolution,
                "origin": [-3.5, -3.0, 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.196,
            }
        )
    )


if __name__ == "__main__":
    templates = json.loads(Path(f"/proc/self/fd/{sys.argv[4]}").read_text())
    service = LaunchService()
    service.include_launch_description(
        build(Path(sys.argv[1]), sys.argv[2], sys.argv[3], templates, "--gamepad" in sys.argv[5:])
    )
    raise SystemExit(service.run())

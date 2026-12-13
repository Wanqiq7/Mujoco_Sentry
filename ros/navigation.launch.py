"""MuJoCo-owned launch: installed consumers, no Gazebo or hardware drivers."""

import base64
import json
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
    actions = [SetUseSimTime(True)]
    if world == "rmuc-2026":
        resource = assets / "worlds/rmuc-2026"
        map_file = output / "map.yaml"
        metadata = yaml.safe_load(templates["map.yaml"])
        metadata["image"] = str(resource / metadata["image"])
        map_file.write_text(yaml.safe_dump(metadata))
        params = yaml.safe_load(templates["gicp_sim.yaml"])
        gicp = params["gicp_relocalization_node"]["ros__parameters"]
        pose = [
            *map(float, contract["origin_xyz"]),
            0.0,
            0.0,
            float(contract["origin_yaw"]),
        ]
        gicp.update(
            target_pcd_file=str(resource / "map.pcd"),
            initial_pose=pose,
            default_pose_on_timeout=list(pose),
            require_convergence_before_tf=True,
            enable_continuous_relocalization=True,
            timeout_seconds=30.0,
        )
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
    else:
        map_file = output / "map.yaml"
        if "slalom.yaml" in templates:
            metadata = yaml.safe_load(templates["slalom.yaml"])
            if metadata["image"] != "slalom.pgm" or metadata["origin"] != [0, 0, 0] or metadata["resolution"] != 0.05:
                raise ValueError("Installed slalom map does not match the MuJoCo scene")
            (output / "map.pgm").write_bytes(base64.b64decode(templates["slalom.pgm"], validate=True))
            metadata["image"] = str(output / "map.pgm")
            map_file.write_text(yaml.safe_dump(metadata))
        else:
            create_simple_map(output)
        actions.append(
            transform(
                "map", "camera_init", contract["origin_xyz"], contract["origin_yaw"]
            )
        )
    parameters = output / "point-lio.yaml"
    if phase in ("navigation", "full"):
        share = Path(get_package_share_directory("navi2"))
        params = yaml.safe_load(templates["sentry1.yaml"])

        def configure(value):
            if isinstance(value, dict):
                for key, child in value.items():
                    if key == "ros__parameters":
                        child["use_sim_time"] = True
                    if key == "robot_base_frame":
                        value[key] = "base_link"
                    configure(child)

        configure(params)
        from sentry_simulation.real_robot import configure_navigation

        configure_navigation(
            params,
            {
                "navigation_radius": 0.321,
                "chassis_radius": 0.321,
                "body_to_base": contract["blind_center"],
                "robot_height": 0.35,
            },
        )
        controller = params["controller_server"]["ros__parameters"]["FollowPath"]
        # The hardware profile's 0.1 m/s output deadband traps the small
        # startup commands of long RMUC trajectories at rest. The simulator
        # has no motor deadband; retain the controller's default 0.02 m/s
        # noise threshold so the reference can advance from its first point.
        controller["deadzone_speed_threshold"] = 0.02
        controller["performance"].update(
            detailed_csv_enable=True,
            mpc_csv_path=str(output / "mpc.csv"),
            run_id=output.name,
            scenario=world,
            variant="mujoco",
        )
        params["map_server"]["ros__parameters"]["yaml_filename"] = str(map_file)
        params["planner_server"]["ros__parameters"]["MincoPlanner"]["rog_map"][
            "projection"
        ]["prior_map"]["yaml_path"] = str(map_file)
        parameters = output / "navigation.yaml"
        parameters.write_text(yaml.safe_dump(params))
        navigation = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/navigation_launch.py")),
            launch_arguments={
                "use_sim_time": "true",
                "autostart": "false" if phase == "full" else "true",
                "use_composition": "False",
                "params_file": str(parameters),
                "planner_container_name": "livox_pointlio_container",
            }.items(),
        )
        if phase == "full":
            navigation = GroupAction(
                [
                    SetRemap(
                        src="/navigate_to_pose",
                        dst="/sentry/simulation/nav2_navigate_to_pose",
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
            actions += [
                Node(
                    executable=sys.executable,
                    arguments=[str(Path(__file__).with_name("mujoco_readiness.py"))],
                    parameters=[{"use_sim_time": True}],
                    output="screen",
                ),
                Node(
                    executable=sys.executable,
                    arguments=[str(Path(__file__).with_name("mujoco_tunnel_navigation.py"))],
                    parameters=[tunnel_parameters],
                    remappings=[("/navigate_to_pose", "/sim/gamepad/navigation_backend")] if gamepad else [],
                    output="screen",
                ),
            ]
        if gamepad:
            if phase != "full":
                navigation = GroupAction([
                    SetRemap(src="/navigate_to_pose", dst="/sim/gamepad/navigation_backend"),
                    navigation,
                ])
            gate_parameters = {"use_sim_time": True, "require_posture": phase == "full"}
            if phase == "full":
                gate_parameters["clearance_rectangles"] = [
                    float(tunnel[key])
                    for tunnel in tunnels.values()
                    for key in (("west", "east", "south_clear", "north_clear")
                                if tunnel.get("axis") == "y"
                                else ("west_clear", "east_clear", "south", "north"))
                ]
            actions.append(Node(
                executable=sys.executable,
                arguments=[str(Path(__file__).with_name("gamepad_navigation.py"))],
                parameters=[gate_parameters],
                output="screen",
            ))
        actions += [
            Node(
                executable=sys.executable,
                arguments=[str(Path(__file__).with_name("mujoco_cmd_adapter.py"))],
                parameters=[
                    {
                        "use_sim_time": True,
                        "input_frame": "camera_init",
                        "predict_body_yaw": True,
                        "output_topic": "/sim/gamepad/backend_velocity" if gamepad else "/sim/cmd_vel",
                        "gimbal_status_topic": (
                            "/sentry/gimbal/status" if phase == "full" else ""
                        ),
                    }
                ],
                output="screen",
            ),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                parameters=[str(parameters)],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": True,
                        "node_names": ["map_server"],
                    }
                ],
            ),
            navigation,
        ]
    container = ComposableNodeContainer(
        name="livox_pointlio_container",
        namespace="",
        package="sentry_simulation",
        executable="simulation_container",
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

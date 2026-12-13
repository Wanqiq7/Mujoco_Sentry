"""RViz configuration for the installed navigation interfaces."""

from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
import subprocess

import yaml


@dataclass(frozen=True)
class RVizView:
    config: dict
    waypoints: bytes | None = None

    def write(self, output):
        config = self.config
        if self.waypoints is not None:
            # RViz reopens the CSV on each reset. Give each epoch its own frozen input.
            route = output / "slalom-waypoints.csv"
            with route.open("xb") as stream:
                stream.write(self.waypoints)
            config = deepcopy(config)
            tools = config["Visualization Manager"]["Tools"]
            for tool in tools:
                if tool["Class"] == "waypoint_editor/WaypointEditorTool":
                    tool["Waypoint File"] = str(route.absolute())
        path = output / "navigation.rviz"
        with path.open("x", encoding="utf-8") as stream:
            yaml.safe_dump(config, stream, sort_keys=False, allow_unicode=True)
        return path


def navigation_view(share, world):
    """Use the installed navi2 layout, applying only the simulation display overrides."""
    path = share / "config/our.rviz"
    try:
        config = yaml.safe_load(path.read_text(encoding="utf-8"))
        manager = config["Visualization Manager"]
        displays = manager["Displays"]
        for display in displays:
            if (
                display.get("Class") == "rviz_default_plugins/PointCloud2"
                and display.get("Topic", {}).get("Value") == "/cloud_registered_full"
            ):
                display.update(Enabled=True, Value=True)
                break
        else:
            raise ValueError("missing /cloud_registered_full PointCloud2 display")
        if world != "slalom":
            return RVizView(config)

        manager["Views"]["Current"]["Focal Point"].update(X=5.5, Y=4.0)
        config["Panels"].append(
            {"Class": "waypoint_editor/WaypointEditorPanel", "Name": "Waypoint Editor"}
        )
        displays.extend(
            [
                {
                    "Class": "rviz_default_plugins/InteractiveMarkers",
                    "Name": "Editable waypoints",
                    "Enabled": True,
                    "Interactive Markers Namespace": "/interactive_marker_server",
                    "Show Visual Aids": False,
                    "Value": True,
                },
                {
                    "Class": "rviz_default_plugins/Marker",
                    "Name": "Waypoint order",
                    "Enabled": True,
                    "Topic": {"Value": "/waypoint_line"},
                    "Value": True,
                },
            ]
        )
        tools = manager["Tools"]
        for plugin in (
            "rviz_default_plugins/Interact",
            "waypoint_editor/WaypointEditorTool",
        ):
            if not any(tool["Class"] == plugin for tool in tools):
                tools.append({"Class": plugin})
    except (yaml.YAMLError, KeyError, TypeError, AttributeError, ValueError) as error:
        raise RuntimeError(
            f"Invalid navigation RViz profile {path}: {error}"
        ) from error
    return RVizView(config, (share / "maps/slalom/waypoints.csv").read_bytes())


def sensor_view():
    """Keep the existing lightweight view for phases without a planner install."""

    def topic(name, transient=False, sensor=False):
        return {
            "Value": name,
            "Depth": 5,
            "History Policy": "Keep Last",
            "Reliability Policy": "Best Effort" if sensor else "Reliable",
            "Durability Policy": "Transient Local" if transient else "Volatile",
        }

    config = {
        "Panels": [
            {"Class": "rviz_common/Displays", "Name": "Displays"},
            {"Class": "nav2_rviz_plugins/Navigation 2", "Name": "Navigation 2"},
        ],
        "Visualization Manager": {
            "Class": "",
            "Enabled": True,
            "Global Options": {
                "Fixed Frame": "map",
                "Frame Rate": 20,
                "Background Color": "30; 35; 42",
            },
            "Displays": [
                {
                    "Class": "rviz_default_plugins/Map",
                    "Name": "Navigation map",
                    "Enabled": True,
                    "Alpha": 0.8,
                    "Topic": topic("/map", transient=True),
                    "Color Scheme": "map",
                    "Use Timestamp": False,
                },
                {
                    "Class": "rviz_default_plugins/PointCloud2",
                    "Name": "Point-LIO cloud",
                    "Enabled": True,
                    "Topic": topic("/cloud_registered_full", sensor=True),
                    "Position Transformer": "XYZ",
                    "Color Transformer": "AxisColor",
                    "Axis": "Z",
                    "Style": "Points",
                    "Size (Pixels)": 2,
                    "Decay Time": 0,
                    "Use Fixed Frame": True,
                },
                {
                    "Class": "rviz_default_plugins/TF",
                    "Name": "Robot frames",
                    "Enabled": True,
                    "Show Names": False,
                    "Show Axes": True,
                    "Show Arrows": False,
                    "Marker Scale": 0.4,
                },
                {
                    "Class": "rviz_default_plugins/Odometry",
                    "Name": "Chassis estimate",
                    "Enabled": True,
                    "Topic": topic("/chassis/odom", sensor=True),
                    "Keep": 1,
                    "Shape": "Arrow",
                },
                {
                    "Class": "rviz_default_plugins/Path",
                    "Name": "Navigation path",
                    "Enabled": True,
                    "Topic": topic("/plan"),
                    "Color": "45; 220; 140",
                    "Line Style": "Billboards",
                    "Line Width": 0.04,
                },
            ],
            "Tools": [
                {"Class": "rviz_default_plugins/MoveCamera"},
                {"Class": "rviz_default_plugins/Select"},
                {"Class": "nav2_rviz_plugins/GoalTool"},
            ],
            "Views": {
                "Current": {
                    "Class": "rviz_default_plugins/Orbit",
                    "Target Frame": "<Fixed Frame>",
                    "Distance": 26,
                    "Yaw": 0,
                    "Pitch": 1.4,
                    "Focal Point": {"X": 11, "Y": 7.5, "Z": 0},
                    "Near Clip Distance": 0.01,
                }
            },
        },
        "Window Geometry": {"Width": 1150, "Height": 800},
    }
    return RVizView(config)


def start_rviz(output, view):
    from ament_index_python.packages import get_package_prefix

    path = view.write(output)
    executable = Path(get_package_prefix("rviz2")) / "lib/rviz2/rviz2"
    return subprocess.Popen(
        [str(executable), "-d", str(path), "--ros-args", "-p", "use_sim_time:=true"],
        cwd=output,
        start_new_session=True,
    )

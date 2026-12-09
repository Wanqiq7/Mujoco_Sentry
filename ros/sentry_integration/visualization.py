"""RViz configuration for the installed navigation interfaces."""

from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml


def start_rviz(output):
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
    path = output / "navigation.rviz"
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    executable = Path(get_package_prefix("rviz2")) / "lib/rviz2/rviz2"
    return subprocess.Popen(
        [str(executable), "-d", str(path), "--ros-args", "-p", "use_sim_time:=true"],
        cwd=output,
        start_new_session=True,
    )

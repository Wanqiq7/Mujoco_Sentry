import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from .audit import compare, save, snapshot


def configure_environment(prefix):
    if os.environ.get("SENTRY_ROS_CONFIGURED") == "1":
        return
    setup = None if os.environ.get("ROS_DISTRO") == "jazzy" else Path("/opt/ros/jazzy/setup.bash")
    if setup is not None and not setup.is_file():
        raise RuntimeError("ROS 2 Jazzy is required: /opt/ros/jazzy/setup.bash is missing")
    if prefix and not (prefix / "local_setup.bash").is_file():
        raise RuntimeError(f"Navigation install prefix lacks local_setup.bash: {prefix}")
    command = 'if [ -n "$1" ]; then source "$1"; fi; if [ -n "$2" ]; then source "$2/local_setup.bash"; fi; exec "$3" "$4" "${@:5}"'
    env = {**os.environ, "SENTRY_ROS_CONFIGURED": "1", "PYTHONDONTWRITEBYTECODE": "1"}
    os.execvpe("bash", ["bash", "-c", command, "sentry-ros", str(setup) if setup else "",
                         str(prefix) if prefix else "", sys.executable, sys.argv[0], *sys.argv[1:]], env)


def check_dependencies(prefix):
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError(f"Expected ROS_DISTRO=jazzy, got {os.environ.get('ROS_DISTRO')!r}")
    try:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        from rosidl_runtime_py.utilities import get_message
        for message in ("rosgraph_msgs/msg/Clock", "nav_msgs/msg/Odometry",
                        "sensor_msgs/msg/Imu", "livox_ros_driver2/msg/CustomMsg",
                        "ros_interfaces/msg/YawJointState", "ros_interfaces/msg/Behavior"):
            get_message(message)
        for package in ("point_lio", "icp_relocalization", "minco_planner",
                        "minco_controller", "navi2", "sentry_simulation",
                        "livox_ros_driver2", "ros_interfaces"):
            get_package_share_directory(package)
            origin = Path(get_package_prefix(package)).resolve()
            if prefix and origin != prefix and prefix not in origin.parents:
                raise RuntimeError(f"Package {package} resolved outside selected prefix: {origin}")
        resource = (Path(get_package_prefix("point_lio")) /
                    "share/ament_index/resource_index/rclcpp_components/point_lio")
        if "point_lio::LaserMappingNode" not in resource.read_text():
            raise RuntimeError("Installed Point-LIO component is missing")
        library = Path(get_package_prefix("point_lio")) / "lib/libpoint_lio_component.so"
        for path in (library,
                     Path(get_package_share_directory("sentry_simulation")) / "config/point_lio_sim.yaml",
                     Path(get_package_share_directory("navi2")) / "params/sentry1.yaml"):
            if not path.is_file():
                raise RuntimeError(f"Required navigation resource is missing: {path}")
        linked = subprocess.run(["ldd", str(library)], capture_output=True, text=True, check=True)
        if "not found" in linked.stdout:
            raise RuntimeError(f"Point-LIO library dependencies are missing:\n{linked.stdout}")
    except (ImportError, LookupError, OSError) as error:
        raise RuntimeError(f"Missing/incompatible navigation installation: {error}") from error


def validate_outputs(arguments, output):
    for index, argument in enumerate(arguments):
        if argument in ("--csv", "--xml", "--snapshot-dir", "--render-video", "--lidar-ply"):
            if index + 1 == len(arguments):
                raise RuntimeError(f"Missing value for {argument}")
            path = Path(arguments[index + 1])
            path = (output / path).resolve() if not path.is_absolute() else path.resolve()
            if output not in path.parents:
                raise RuntimeError(f"{argument} must write inside --output: {path}")


def main():
    parser = argparse.ArgumentParser(description="Optional MuJoCo / ROS 2 Jazzy integration")
    parser.add_argument("--navigation-prefix", type=Path)
    parser.add_argument("--navigation-workspace", type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--preflight", action="store_true")
    args, simulation_args = parser.parse_known_args()
    try:
        args.output = args.output.resolve()
        if args.navigation_prefix:
            args.navigation_prefix = args.navigation_prefix.resolve()
        workspace = args.navigation_workspace or (
            args.navigation_prefix.parent if args.navigation_prefix else None)
        if workspace is None:
            raise RuntimeError("Use --navigation-workspace to audit a preconfigured ROS environment")
        workspace = workspace.resolve()
        if not (workspace / ".git").exists():
            raise RuntimeError(f"Navigation workspace is not a Git checkout: {workspace}")
        if args.output == workspace or workspace in args.output.parents:
            raise RuntimeError("--output must be outside the read-only navigation workspace")
        args.output.mkdir(parents=True, exist_ok=True)
        os.environ.update(ROS_LOG_DIR=str(args.output / "ros-log"),
                          ROS_HOME=str(args.output / "ros-home"),
                          PYTHONDONTWRITEBYTECODE="1")
        configure_environment(args.navigation_prefix)
        check_dependencies(args.navigation_prefix)
        validate_outputs(simulation_args, args.output)
        before = snapshot(workspace)
        save(args.output / "navigation-before.json", before)
        result = 0
        child = None
        old_handlers = {}
        try:
            if not args.preflight:
                root = Path(sys.argv[0]).resolve().parents[1]
                installed = root / "libexec/sentry-ros"
                binary = (args.binary or (installed if installed.is_file() else
                                         root / "build-ros/sentry-ros")).resolve()
                if not binary.is_file():
                    raise RuntimeError(f"Optional ROS executable is missing: {binary}. "
                                       "Configure with -DSENTRY_WITH_ROS=ON and build first.")
                command = [str(binary), "--headless", "--duration", "3600",
                           "--csv", str(args.output / "simulation.csv"), *simulation_args]
                save(args.output / "run.json", {"command": command, "ros_distro": "jazzy",
                                               "navigation_workspace": str(workspace)})
                def forward(signum, _frame):
                    nonlocal shutdown_at
                    shutdown_at = shutdown_at or time.monotonic()
                    if child is not None and child.poll() is None:
                        os.killpg(child.pid, signum)
                shutdown_at = None
                for sig in (signal.SIGINT, signal.SIGTERM):
                    old_handlers[sig] = signal.signal(sig, forward)
                child = subprocess.Popen(command, cwd=args.output, start_new_session=True)
                while child.poll() is None:
                    if shutdown_at is not None and time.monotonic() - shutdown_at > 5:
                        os.killpg(child.pid, signal.SIGKILL)
                    time.sleep(.05)
                result = child.wait()
        finally:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)
            after = snapshot(workspace)
            save(args.output / "navigation-after.json", after)
            audit = compare(before, after)
            save(args.output / "audit-result.json", audit)
            if not audit["unchanged"]:
                print("Navigation workspace changed; see audit-result.json", file=sys.stderr)
                result = 2
        return result
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        print(f"sentry-ros: {error}", file=sys.stderr)
        return 1

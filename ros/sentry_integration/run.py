import argparse
import hashlib
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

from .audit import compare, save, snapshot
from .startup import startup_inputs
from .navigation_config import apply_rmuc_route, executor_parameters
from .stack import navigation_environment

RESET_REQUESTED = 75


def configure_environment(prefix):
    if os.environ.get("SENTRY_ROS_CONFIGURED") == "1":
        return
    setup = (
        None
        if os.environ.get("ROS_DISTRO") == "jazzy"
        else Path(os.environ.get("ROS_SETUP", "/opt/ros/jazzy/setup.bash"))
    )
    if setup is not None and not setup.is_file():
        raise RuntimeError(
            f"ROS 2 Jazzy setup file is missing: {setup}"
        )
    if prefix and not (prefix / "local_setup.bash").is_file():
        raise RuntimeError(
            f"Navigation install prefix lacks local_setup.bash: {prefix}"
        )
    command = 'set -e; if [ -n "$1" ]; then source "$1"; fi; if [ -n "$2" ]; then source "$2/local_setup.bash"; fi; exec "$3" "$4" "${@:5}"'
    env = {**os.environ, "SENTRY_ROS_CONFIGURED": "1", "PYTHONDONTWRITEBYTECODE": "1"}
    os.execvpe(
        "bash",
        [
            "bash",
            "-c",
            command,
            "sentry-sim",
            str(setup) if setup else "",
            str(prefix) if prefix else "",
            sys.executable,
            sys.argv[0],
            *sys.argv[1:],
        ],
        env,
    )


def check_dependencies(prefix, phase, world, rviz=False, route=None):
    if route is not None and (world != "rmuc-2026" or phase != "full"):
        raise RuntimeError("rmuc-navigation requires rmuc-2026/full")
    route_dir = None
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError(
            f"Expected ROS_DISTRO=jazzy, got {os.environ.get('ROS_DISTRO')!r}"
        )
    if rviz and phase in ("navigation", "full"):
        simulator = Path(sys.argv[0]).resolve().parents[1]
        for relative in ("lib/libsentry_rviz_plugins.so", "share/sentry_rviz_plugins/plugins.xml"):
            if not (simulator / relative).is_file():
                raise RuntimeError(f"Missing Sentry RViz plugin: {simulator / relative}; rebuild the simulator")
    try:
        from ament_index_python.packages import (
            get_package_prefix,
            get_package_share_directory,
        )
        from rosidl_runtime_py.utilities import get_action, get_message, get_service

        messages = [
            "rosgraph_msgs/msg/Clock", "nav_msgs/msg/Odometry", "sensor_msgs/msg/Imu",
            "sensor_msgs/msg/JointState", "livox_ros_driver2/msg/CustomMsg",
            "ros_interfaces/msg/YawJointState",
        ]
        packages = ["livox_ros_driver2", "ros_interfaces"]
        if phase != "bridge":
            messages.append("ros_interfaces/msg/Behavior")
            packages.append("point_lio")
            if world == "rmuc-2026" or phase in ("navigation", "full"):
                packages.append("icp_relocalization")
        if phase in ("navigation", "full"):
            packages.extend(("minco_planner", "minco_controller", "navi2"))
            messages.append("ros_interfaces/msg/MpcPositionCommand")
            get_action("ros_interfaces/action/NavigateToPose")
            get_service("lifecycle_msgs/srv/GetState")
            get_service("lifecycle_msgs/srv/ChangeState")
            if rviz and world == "slalom":
                packages.append("waypoint_editor")
        if rviz:
            rviz_binary = Path(get_package_prefix("rviz2")) / "lib/rviz2/rviz2"
            if not rviz_binary.is_file():
                raise RuntimeError(f"RViz executable is missing: {rviz_binary}")
        for message in messages:
            try:
                get_message(message)
            except (ImportError, LookupError, AttributeError) as error:
                raise RuntimeError(f"Missing message {message}: {error}") from error
        for package in packages:
            get_package_share_directory(package)
            origin = Path(get_package_prefix(package)).resolve()
            if prefix and origin != prefix and prefix not in origin.parents:
                raise RuntimeError(
                    f"Package {package} resolved outside selected prefix: {origin}"
                )
        if phase == "bridge":
            return
        resource = (
            Path(get_package_prefix("point_lio"))
            / "share/ament_index/resource_index/rclcpp_components/point_lio"
        )
        if "point_lio::LaserMappingNode" not in resource.read_text():
            raise RuntimeError("Installed Point-LIO component is missing")
        library = (
            Path(get_package_prefix("point_lio")) / "lib/libpoint_lio_component.so"
        )
        config_dir = Path(__file__).resolve().parents[1] / "config"
        resources = [library, config_dir / "point_lio_sim.yaml"]
        binaries = [library]
        if world == "rmuc-2026" or phase in ("navigation", "full"):
            resources.append(config_dir / "gicp_sim.yaml")
        if phase in ("navigation", "full"):
            share = Path(get_package_share_directory("navi2"))
            profile = share / "params/sentry1.yaml"
            resources += [profile, share / "launch/navigation_launch.py"]
            executor = Path(get_package_prefix("navi2")) / "lib/navi2/nav_executor"
            resources.append(executor)
            binaries.append(executor)
        if phase == "full":
            coordinator = Path(sys.argv[0]).resolve().with_name("sentry-tunnel-navigation")
            resources.append(coordinator)
            binaries.append(coordinator)
        for path in resources:
            if not path.is_file():
                raise RuntimeError(f"Required navigation resource is missing: {path}")
        if phase in ("navigation", "full"):
            nav = executor_parameters(yaml.safe_load(profile.read_text()), profile)
            if route is not None:
                apply_rmuc_route(nav, route)
                route_dir = Path(sys.argv[0]).resolve().parents[1] / "lib/rmuc-route"
                base = Path(get_package_prefix("minco_planner")) / "lib/libminco_planner.so"
                if not (route_dir / "base.sha256").is_file():
                    raise RuntimeError("Missing tunnel-time-v1. Rebuild with navigation sources.")
                if hashlib.sha256(base.read_bytes()).hexdigest() != (route_dir / "base.sha256").read_text().strip():
                    raise RuntimeError("Navigation planner changed. Rebuild tunnel-time-v1 with ./build.bash")
        for binary in binaries:
            linked = subprocess.run(
                ["ldd", str(binary)], capture_output=True, text=True, check=True,
                env=navigation_environment(route_dir),
            )
            if "not found" in linked.stdout:
                raise RuntimeError(f"Runtime dependencies are missing for {binary}:\n{linked.stdout}")
            if route_dir and binary == executor:
                expected = route_dir / "libminco_planner.so"
                if f"libminco_planner.so => {expected} " not in linked.stdout:
                    raise RuntimeError(f"nav_executor did not resolve the experimental planner {expected}")
                print(f"[navigation] planner={expected} rmuc-navigation={route}", flush=True)
        return route_dir
    except (ImportError, LookupError, OSError) as error:
        raise RuntimeError(
            f"Missing/incompatible navigation installation: {error}"
        ) from error


def validate_outputs(arguments, output):
    for index, argument in enumerate(arguments):
        if argument in (
            "--csv",
            "--xml",
            "--snapshot-dir",
            "--render-video",
            "--lidar-ply",
        ):
            if index + 1 == len(arguments):
                raise RuntimeError(f"Missing value for {argument}")
            path = Path(arguments[index + 1])
            path = (
                (output / path).resolve() if not path.is_absolute() else path.resolve()
            )
            if output not in path.parents:
                raise RuntimeError(f"{argument} must write inside --output: {path}")


def stop_process(process, sig=signal.SIGINT):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run_epoch(args, simulation_args, output, control, inputs, view):
    output.mkdir(parents=True, exist_ok=True)
    os.environ.update(
        SENTRY_SIM_EPOCH=os.urandom(16).hex(),
        ROS_LOG_DIR=str(output / "ros-log"),
        ROS_HOME=str(output / "ros-home"),
        XDG_CACHE_HOME=str(output / "cache"),
        TMPDIR=str(output / "tmp"),
    )
    (output / "tmp").mkdir(exist_ok=True)
    root = Path(sys.argv[0]).resolve().parents[1]
    installed = root / "libexec/sentry-ros"
    binary = (args.binary or installed).resolve()
    if not binary.is_file():
        raise RuntimeError(
            f"ROS executable is missing: {binary}. Rebuild with ./build.bash first."
        )
    defaults = ["--scene", args.world]
    gamepad = any(flag in simulation_args for flag in ("--gamepad", "--ros-handover"))
    if args.phase in ("navigation", "full") and not gamepad:
        defaults.append("--wait-for-localization")
    # Keep application defaults ahead of an optional trailing --ros-args block.
    options = [
        *([] if args.gui else ["--headless"]),
        *([] if "--duration" in simulation_args else ["--duration", "3600"]),
        "--csv",
        str(output / "simulation.csv"),
        *defaults,
        *simulation_args,
    ]
    save(
        output / "run.json",
        {
            "command": [str(binary), "--config", str(args.config), *options],
            "ros_distro": "jazzy",
            "phase": args.phase,
            "world": args.world,
            "rmuc_navigation": args.rmuc_navigation,
        },
    )
    stack = gimbal = rviz = None
    born = time.time_ns()
    # Keep the source path in run.json; only the native child needs the fd.
    child = subprocess.Popen(
        [
            str(binary),
            "--config", f"/proc/self/fd/{inputs.simulation}",
            "--startup-model-fd", str(inputs.model),
            "--startup-wiring-fd", str(inputs.wiring),
            "--startup-firmware-fd", str(inputs.firmware),
            *options,
        ],
        cwd=output,
        start_new_session=True,
        pass_fds=(inputs.simulation, inputs.model, inputs.wiring, inputs.firmware),
    )
    control["child"] = child
    try:
        contract = output / "sensor-contract.yaml"
        deadline = time.monotonic() + 30
        while child.poll() is None and time.monotonic() < deadline:
            if contract.is_file() and contract.stat().st_mtime_ns >= born:
                break
            time.sleep(0.05)
        if not contract.is_file() or contract.stat().st_mtime_ns < born:
            if control["stop"]:
                return 0
            raise RuntimeError("Simulator did not produce a fresh sensor contract")
        if child.poll() is not None:
            return child.returncode
        # The native sensor publisher already supplies joint and mount feedback.
        # The bridge phase has no policy or navigation processes.
        if args.phase != "bridge":
            gimbal = subprocess.Popen(
                [sys.executable, str(Path(__file__).with_name("gimbal.py")), str(contract)],
                cwd=output,
                start_new_session=True,
            )
        if view is not None:
            from .visualization import start_rviz

            rviz = start_rviz(output, view)
        if args.phase != "bridge":
            from .stack import start_stack

            try:
                stack = start_stack(
                    output, args.phase, args.world, child, inputs.navigation,
                    gamepad,
                )
            except RuntimeError:
                if control["stop"]:
                    return 0
                raise
        while child.poll() is None:
            for label, process in (("Navigation", stack), ("Posture", gimbal)):
                if process is not None and process.poll() is not None:
                    raise RuntimeError(
                        f"{label} process exited with code {process.returncode}"
                    )
            if control["stop"] and time.monotonic() - control["stop"] > 5:
                stop_process(child, signal.SIGKILL)
            time.sleep(0.05)
        return child.returncode
    finally:
        stop_process(rviz)
        stop_process(stack)
        stop_process(gimbal)
        stop_process(child, signal.SIGTERM)
        control["child"] = None


def main():
    parser = argparse.ArgumentParser(
        prog="sentry-sim",
        description="MuJoCo / ROS 2 Jazzy navigation (navigation.enabled: true)"
    )
    # The packaged integration check invokes this entry without the public launcher.
    parser.add_argument(
        "--config", type=Path,
        default=Path(sys.argv[0]).resolve().parents[1] / "share/sentry/config/simulation.yaml",
    )
    parser.add_argument("--navigation-prefix", type=Path)
    parser.add_argument("--rmuc-navigation", type=yaml.safe_load)
    parser.add_argument("--navigation-workspace", type=Path)
    parser.add_argument("--binary", type=Path)
    parser.add_argument(
        "--output", type=Path, help="Run directory (default: output/navigation-<timestamp>)"
    )
    parser.add_argument("--preflight", action="store_true")
    parser.add_argument(
        "--gui", action="store_true", help="Show the live MuJoCo window"
    )
    parser.add_argument(
        "--rviz", action="store_true", help="Open RViz with navigation displays"
    )
    parser.add_argument(
        "--phase", choices=("bridge", "lio", "navigation", "full"), default="full"
    )
    parser.add_argument(
        "--scene", "--world", dest="world",
        choices=("template", "flat", "simple", "simple-tunnel", "slalom", "rmuc-2026"), default=None
    )
    args, simulation_args = parser.parse_known_args()
    if args.world is None:
        args.world = "rmuc-2026" if args.phase in ("navigation", "full") else "template"
    try:
        if args.world in ("template", "flat") and args.phase in ("navigation", "full"):
            raise RuntimeError("No GICP landmarks in this scene. Use --phase lio or --scene rmuc-2026")
        if args.world == "slalom" and args.phase == "full":
            raise RuntimeError("Slalom has no legacy tunnel policy; select --phase bridge, lio or navigation")
        if any(flag in simulation_args for flag in ("--gamepad", "--ros-handover")) and not args.gui:
            raise RuntimeError("Gamepad input requires --gui")
        if (args.gui or args.rviz) and not os.environ.get("DISPLAY"):
            raise RuntimeError("--gui/--rviz requires a desktop DISPLAY")
        args.output = (args.output or Path(f"output/navigation-{time.time_ns()}")).resolve()
        # Only the conventional development install has a known source tree.
        # A supplied prefix may sit inside an unrelated checkout on the target.
        default_workspace = Path.home() / "Sentry/navi_minco_bit_jazzy"
        if args.navigation_prefix is None and args.navigation_workspace is None:
            args.navigation_prefix = Path(
                os.environ.get("NAVIGATION_PREFIX") or default_workspace / "install"
            )
        if args.navigation_prefix:
            args.navigation_prefix = args.navigation_prefix.resolve()
        audit_root = args.navigation_prefix
        if args.navigation_workspace:
            audit_root = args.navigation_workspace.resolve()
            if not (audit_root / ".git").exists():
                raise RuntimeError(f"Navigation workspace is not a Git checkout: {audit_root}")
        elif audit_root == default_workspace / "install" and (default_workspace / ".git").exists():
            audit_root = default_workspace
        dependency_roots = [audit_root]
        if args.navigation_prefix and args.navigation_prefix != audit_root:
            dependency_roots.append(args.navigation_prefix)
        for dependency in dependency_roots:
            if args.output == dependency or dependency in args.output.parents:
                raise RuntimeError(
                    "--output must be outside the read-only navigation workspace and install prefix"
                )
        # Keep Warp's version-isolated CUDA kernel cache persistent across runs
        # and reset epochs before run_epoch() isolates XDG_CACHE_HOME per output.
        if not os.environ.get("WARP_CACHE_PATH"):
            xdg_cache = os.environ.get("XDG_CACHE_HOME")
            cache_root = Path(xdg_cache) if xdg_cache else Path.home() / ".cache"
            os.environ["WARP_CACHE_PATH"] = str(cache_root / "warp")
        os.environ.update(PYTHONDONTWRITEBYTECODE="1")
        configure_environment(args.navigation_prefix)
        args.route_dir = check_dependencies(
            args.navigation_prefix, args.phase, args.world, args.rviz, args.rmuc_navigation
        )
        view = None
        if args.rviz:
            from ament_index_python.packages import get_package_share_directory
            from .visualization import navigation_view, sensor_view

            # Resolve once before the epoch loop, including during --preflight.
            if args.phase in ("navigation", "full"):
                view = navigation_view(Path(get_package_share_directory("navi2")), args.world)
            else:
                view = sensor_view()
        validate_outputs(simulation_args, args.output)
        args.output.mkdir(parents=True, exist_ok=True)
        print(f"Navigation output: {args.output}", flush=True)
        before = snapshot(audit_root, dependency_roots)
        save(args.output / "navigation-before.json", before)
        control = {"stop": None, "child": None}

        def forward(signum, _frame):
            control["stop"] = control["stop"] or time.monotonic()
            child = control["child"]
            if child is not None and child.poll() is None:
                # Let the native owner finish the in-flight scan and release
                # its worker. Signalling the worker concurrently can turn a
                # normal stop into a disconnected-sensor error.
                try:
                    child.send_signal(signum)
                except ProcessLookupError:
                    pass

        old = {
            sig: signal.signal(sig, forward) for sig in (signal.SIGINT, signal.SIGTERM)
        }
        result = 0
        epoch = 0
        try:
            if not args.preflight:
                with startup_inputs(args, simulation_args) as inputs:
                    while True:
                        output = (
                            args.output
                            if epoch == 0
                            else args.output / f"epoch-{epoch:03d}"
                        )
                        result = run_epoch(
                            args, simulation_args, output, control, inputs, view
                        )
                        if result != RESET_REQUESTED or control["stop"]:
                            break
                        epoch += 1
                        print(
                            f"Restarting owned simulation and navigation processes: epoch {epoch}",
                            flush=True,
                        )
            save(
                args.output / "lifecycle.json",
                {"epochs": epoch + 1, "last_result": result},
            )
        finally:
            for sig, handler in old.items():
                signal.signal(sig, handler)
            after = snapshot(audit_root, dependency_roots)
            save(args.output / "navigation-after.json", after)
            audit = compare(before, after)
            save(args.output / "audit-result.json", audit)
            if not audit["unchanged"]:
                print(
                    "Navigation workspace changed; see audit-result.json",
                    file=sys.stderr,
                )
                result = 2
        return result
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        print(f"sentry-sim: {error}", file=sys.stderr)
        return 1

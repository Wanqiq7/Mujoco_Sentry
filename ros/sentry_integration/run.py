import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from .audit import compare, save, snapshot


def configure_environment(prefix):
    if os.environ.get("SENTRY_ROS_CONFIGURED") == "1":
        return
    setup = (
        None
        if os.environ.get("ROS_DISTRO") == "jazzy"
        else Path("/opt/ros/jazzy/setup.bash")
    )
    if setup is not None and not setup.is_file():
        raise RuntimeError(
            "ROS 2 Jazzy is required: /opt/ros/jazzy/setup.bash is missing"
        )
    if prefix and not (prefix / "local_setup.bash").is_file():
        raise RuntimeError(
            f"Navigation install prefix lacks local_setup.bash: {prefix}"
        )
    command = 'if [ -n "$1" ]; then source "$1"; fi; if [ -n "$2" ]; then source "$2/local_setup.bash"; fi; exec "$3" "$4" "${@:5}"'
    env = {**os.environ, "SENTRY_ROS_CONFIGURED": "1", "PYTHONDONTWRITEBYTECODE": "1"}
    os.execvpe(
        "bash",
        [
            "bash",
            "-c",
            command,
            "sentry-ros",
            str(setup) if setup else "",
            str(prefix) if prefix else "",
            sys.executable,
            sys.argv[0],
            *sys.argv[1:],
        ],
        env,
    )


def check_dependencies(prefix):
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError(
            f"Expected ROS_DISTRO=jazzy, got {os.environ.get('ROS_DISTRO')!r}"
        )
    try:
        from ament_index_python.packages import (
            get_package_prefix,
            get_package_share_directory,
        )
        from rosidl_runtime_py.utilities import get_message

        for message in (
            "rosgraph_msgs/msg/Clock",
            "nav_msgs/msg/Odometry",
            "sensor_msgs/msg/Imu",
            "livox_ros_driver2/msg/CustomMsg",
            "ros_interfaces/msg/YawJointState",
            "ros_interfaces/msg/Behavior",
        ):
            get_message(message)
        for package in (
            "point_lio",
            "icp_relocalization",
            "minco_planner",
            "minco_controller",
            "navi2",
            "sentry_simulation",
            "livox_ros_driver2",
            "ros_interfaces",
        ):
            get_package_share_directory(package)
            origin = Path(get_package_prefix(package)).resolve()
            if prefix and origin != prefix and prefix not in origin.parents:
                raise RuntimeError(
                    f"Package {package} resolved outside selected prefix: {origin}"
                )
        resource = (
            Path(get_package_prefix("point_lio"))
            / "share/ament_index/resource_index/rclcpp_components/point_lio"
        )
        if "point_lio::LaserMappingNode" not in resource.read_text():
            raise RuntimeError("Installed Point-LIO component is missing")
        library = (
            Path(get_package_prefix("point_lio")) / "lib/libpoint_lio_component.so"
        )
        for path in (
            library,
            Path(get_package_share_directory("sentry_simulation"))
            / "config/point_lio_sim.yaml",
            Path(get_package_share_directory("navi2")) / "params/sentry1.yaml",
        ):
            if not path.is_file():
                raise RuntimeError(f"Required navigation resource is missing: {path}")
        linked = subprocess.run(
            ["ldd", str(library)], capture_output=True, text=True, check=True
        )
        if "not found" in linked.stdout:
            raise RuntimeError(
                f"Point-LIO library dependencies are missing:\n{linked.stdout}"
            )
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


@contextmanager
def startup_config(arguments):
    # The launcher has already resolved the launch switches and experiment
    # values. Pin the remaining YAML before the first process starts, so every
    # epoch parses the same bytes even if the source is replaced or deleted.
    if "--config" not in arguments:
        raise RuntimeError("Missing simulation configuration; use sentry-sim")
    source = Path(arguments[arguments.index("--config") + 1])
    fd = os.memfd_create("simulation.yaml", os.MFD_CLOEXEC | os.MFD_ALLOW_SEALING)
    with os.fdopen(fd, "wb") as snapshot:
        with source.open("rb") as stream:
            shutil.copyfileobj(stream, snapshot)
        snapshot.flush()
        fcntl.fcntl(
            fd,
            fcntl.F_ADD_SEALS,
            fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW | fcntl.F_SEAL_SHRINK,
        )
        yield fd


def run_epoch(args, simulation_args, output, control, config_fd):
    output.mkdir(parents=True, exist_ok=True)
    os.environ.update(
        ROS_LOG_DIR=str(output / "ros-log"),
        ROS_HOME=str(output / "ros-home"),
        XDG_CACHE_HOME=str(output / "cache"),
        TMPDIR=str(output / "tmp"),
    )
    (output / "tmp").mkdir(exist_ok=True)
    root = Path(sys.argv[0]).resolve().parents[1]
    installed = root / "libexec/sentry-ros"
    binary = (
        args.binary
        or (installed if installed.is_file() else root / "build-ros/sentry-ros")
    ).resolve()
    if not binary.is_file():
        raise RuntimeError(
            f"Optional ROS executable is missing: {binary}. Configure with -DSENTRY_WITH_ROS=ON and build first."
        )
    defaults = []
    if "--scene" not in simulation_args:
        defaults += ["--scene", args.world]
    if args.world == "rmuc-2026":
        for key, value in (
            ("--spawn-x", "4.6"),
            ("--spawn-y", "7.3"),
            ("--spawn-z", ".143"),
            ("--spawn-yaw", ".04"),
        ):
            if key not in simulation_args:
                defaults += [key, value]
    # Keep application defaults ahead of an optional trailing --ros-args block.
    command = [
        str(binary),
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
            "command": command,
            "ros_distro": "jazzy",
            "phase": args.phase,
            "world": args.world,
        },
    )
    stack = gimbal = rviz = None
    born = time.time_ns()
    # Keep the source path in run.json; only the native child needs the fd.
    command[command.index("--config") + 1] = f"/proc/self/fd/{config_fd}"
    child = subprocess.Popen(
        command, cwd=output, start_new_session=True, pass_fds=(config_fd,)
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
        gimbal = subprocess.Popen(
            [sys.executable, str(Path(__file__).with_name("gimbal.py")), str(contract)],
            cwd=output,
            start_new_session=True,
        )
        if args.rviz:
            from .visualization import start_rviz

            rviz = start_rviz(output)
        if args.phase != "bridge":
            from .stack import start_stack

            try:
                stack = start_stack(output, args.phase, args.world, child)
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
        description="Optional MuJoCo / ROS 2 Jazzy integration"
    )
    parser.add_argument("--navigation-prefix", type=Path)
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
        "--world", choices=("simple", "simple-tunnel", "rmuc-2026"), default="simple"
    )
    args, simulation_args = parser.parse_known_args()
    try:
        if (args.gui or args.rviz) and not os.environ.get("DISPLAY"):
            raise RuntimeError("--gui/--rviz requires a desktop DISPLAY")
        args.output = (args.output or Path(f"output/navigation-{time.time_ns()}")).resolve()
        if args.navigation_prefix is None and args.navigation_workspace is None:
            args.navigation_prefix = Path(
                os.environ.get("NAVIGATION_PREFIX")
                or Path.home() / "Sentry/navi_minco_bit_jazzy/install"
            )
        if args.navigation_prefix:
            args.navigation_prefix = args.navigation_prefix.resolve()
        workspace = args.navigation_workspace or (
            args.navigation_prefix.parent if args.navigation_prefix else None
        )
        if workspace is None:
            raise RuntimeError(
                "Use --navigation-workspace to audit a preconfigured ROS environment"
            )
        workspace = workspace.resolve()
        if not (workspace / ".git").exists():
            raise RuntimeError(
                f"Navigation workspace is not a Git checkout: {workspace}"
            )
        dependency_roots = [workspace]
        if args.navigation_prefix:
            dependency_roots.append(args.navigation_prefix)
        for dependency in dependency_roots:
            if args.output == dependency or dependency in args.output.parents:
                raise RuntimeError(
                    "--output must be outside the read-only navigation workspace and install prefix"
                )
        args.output.mkdir(parents=True, exist_ok=True)
        os.environ.update(PYTHONDONTWRITEBYTECODE="1")
        configure_environment(args.navigation_prefix)
        check_dependencies(args.navigation_prefix)
        validate_outputs(simulation_args, args.output)
        before = snapshot(workspace, dependency_roots)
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
                with startup_config(simulation_args) as config_fd:
                    while True:
                        output = (
                            args.output
                            if epoch == 0
                            else args.output / f"epoch-{epoch:03d}"
                        )
                        result = run_epoch(
                            args, simulation_args, output, control, config_fd
                        )
                        if result != 75 or control["stop"]:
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
            after = snapshot(workspace, dependency_roots)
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
        print(f"sentry-ros: {error}", file=sys.stderr)
        return 1

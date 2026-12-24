"""Session-owned launch inputs. Epochs never reopen the editable YAML files."""
from contextlib import contextmanager
from dataclasses import dataclass
import base64
import fcntl
import json
import os
from pathlib import Path
import sys
import yaml

from .navigation_config import apply_rmuc_route, executor_parameters


@dataclass(frozen=True)
class StartupInputs:
    simulation: int
    model: int
    navigation: int
    wiring: int
    firmware: int


@contextmanager
def memory_file(name, contents=None):
    fd = os.memfd_create(name, os.MFD_CLOEXEC | os.MFD_ALLOW_SEALING)
    with os.fdopen(fd, "wb") as stream:
        if contents is not None:
            stream.write(contents)
            stream.flush()
            fcntl.fcntl(
                fd,
                fcntl.F_ADD_SEALS,
                fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW | fcntl.F_SEAL_SHRINK,
            )
        yield fd


def navigation_templates(args, arguments, simulation):
    if args.phase == "bridge":
        return {}
    from ament_index_python.packages import get_package_share_directory

    config_dir = Path(__file__).resolve().parents[1] / "config"
    templates = {}
    paths = [config_dir / "point_lio_sim.yaml"]
    if args.phase in ("navigation", "full"):
        paths.append(Path(get_package_share_directory("navi2")) / "params/sentry1.yaml")
    if args.world in ("rmuc-2026", "rmuc-2027") or args.phase in ("navigation", "full"):
        paths.append(config_dir / "gicp_sim.yaml")
        assets = Path(sys.argv[0]).resolve().parents[1] / "share/sentry/assets"
        model_dir = None
        for key, value in zip(arguments, arguments[1:]):
            if key == "--assets":
                assets = args.output / value
            elif key == "--model-dir":
                model_dir = args.output / value
        worlds = (model_dir.parent if model_dir else assets) / "worlds"
        if args.world in ("rmuc-2026", "rmuc-2027"):
            # The stock RMUC mission starts on the left. A custom start has
            # no implied side. Never pass spawn coordinates to localization.
            custom = "spawn-x" in (yaml.safe_load(simulation) or {}) or any(
                key in arguments for key in ("--spawn-x", "--assets", "--model-dir")
            )
            if args.phase in ("navigation", "full") and not custom:
                templates["rmuc_start_side"] = "left"
            resource = worlds / args.world
            paths.append(resource / "map.yaml")
            if args.phase == "full" and args.world == "rmuc-2026":
                paths.append(resource / "world.yaml")
        else:
            # Freeze only static course geometry alongside the launch inputs.
            scene = yaml.safe_load((worlds / "scenes.yaml").read_text())[args.world]
            templates["scene.xml"] = (worlds / scene["file"]).read_text()
            # Match Config defaults in native/simulation/session.hpp for partial YAML.
            defaults = {"ramp-start": 1.5, "ramp-y": 0, "ramp-width": 3, "gentle-length": 2,
                        "main-length": 3, "platform-length": 2, "gentle-deg": 3, "main-deg": 12}
            config = yaml.safe_load(simulation) or {}
            templates["terrain"] = {key: float(config.get(key, value)) for key, value in defaults.items()}
            for key, value in zip(arguments, arguments[1:]):
                if key == "--slope-angle" and float(value):
                    templates["terrain"]["main-deg"] = float(value)
    templates.update({path.name: path.read_text() for path in paths})
    if args.phase in ("navigation", "full"):
        profile = yaml.safe_load(templates["sentry1.yaml"])
        nav = executor_parameters(profile, paths[1])
        if args.rmuc_navigation is not None:
            apply_rmuc_route(nav, args.rmuc_navigation)
            if "registration" in args.rmuc_navigation:
                gicp = yaml.safe_load(templates["gicp_sim.yaml"])
                registration = gicp["gicp_relocalization_node"]["ros__parameters"]["registration"]
                for key, value in args.rmuc_navigation["registration"].items():
                    registration[key] = value if key == "plane_knn" else float(value)
                templates["gicp_sim.yaml"] = yaml.safe_dump(gicp)
                print("RMUC GICP registration:", args.rmuc_navigation["registration"], flush=True)
            templates["sentry1.yaml"] = yaml.safe_dump(profile)
            templates["rmuc_navigation"] = args.rmuc_navigation["profile"]
    if args.world == "slalom" and args.phase == "navigation":
        maps = Path(get_package_share_directory("navi2")) / "maps/slalom"
        templates["slalom.yaml"] = (maps / "slalom.yaml").read_text()
        templates["slalom.pgm"] = base64.b64encode((maps / "slalom.pgm").read_bytes()).decode("ascii")
    return templates


@contextmanager
def startup_inputs(args, arguments):
    # Launch and experiment values have already been resolved by the launcher.
    simulation = args.config.read_bytes()
    templates = json.dumps(navigation_templates(args, arguments, simulation)).encode()
    package = Path(sys.argv[0]).resolve().parents[1]
    assets = package / "share/sentry/assets"
    for key, value in zip(arguments, arguments[1:]):
        if key == "--assets":
            assets = (args.output / value).resolve()
    wiring = assets.parent / "config/virtual_mc02.yaml"
    with (
        memory_file("simulation.yaml", simulation) as config,
        memory_file("navigation.json", templates) as navigation,
        # Only the first native session writes and seals the compiled world.
        memory_file("startup.mjb") as model,
        memory_file("virtual_mc02.yaml", wiring.read_bytes()) as hardware,
        memory_file("sentry-firmware", (package / "libexec/sentry-firmware").read_bytes()) as firmware,
    ):
        os.fchmod(firmware, 0o500)
        yield StartupInputs(config, model, navigation, hardware, firmware)

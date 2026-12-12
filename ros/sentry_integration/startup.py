"""Session-owned launch inputs. Epochs never reopen the editable YAML files."""
from contextlib import contextmanager
from dataclasses import dataclass
import base64
import fcntl
import json
import os
from pathlib import Path
import sys


@dataclass(frozen=True)
class StartupInputs:
    simulation: int
    model: int
    navigation: int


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


def navigation_templates(args, arguments):
    if args.phase == "bridge":
        return {}
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("sentry_simulation"))
    paths = [share / "config/point_lio_sim.yaml"]
    if args.phase in ("navigation", "full"):
        paths.append(Path(get_package_share_directory("navi2")) / "params/sentry1.yaml")
    if args.world == "rmuc-2026":
        assets = Path(sys.argv[0]).resolve().parents[1] / "share/sentry/assets"
        model_dir = None
        for key, value in zip(arguments, arguments[1:]):
            if key == "--assets":
                assets = args.output / value
            elif key == "--model-dir":
                model_dir = args.output / value
        resource = (model_dir.parent if model_dir else assets) / "worlds/rmuc-2026"
        paths += [share / "config/gicp_sim.yaml", resource / "map.yaml"]
        if args.phase == "full":
            paths.append(resource / "world.yaml")
    templates = {path.name: path.read_text() for path in paths}
    if args.world == "slalom" and args.phase in ("navigation", "full"):
        maps = Path(get_package_share_directory("navi2")) / "maps/slalom"
        templates["slalom.yaml"] = (maps / "slalom.yaml").read_text()
        templates["slalom.pgm"] = base64.b64encode((maps / "slalom.pgm").read_bytes()).decode("ascii")
    return templates


@contextmanager
def startup_inputs(args, arguments):
    # Launch and experiment values have already been resolved by the launcher.
    templates = json.dumps(navigation_templates(args, arguments)).encode()
    with (
        memory_file("simulation.yaml", args.config.read_bytes()) as config,
        memory_file("navigation.json", templates) as navigation,
        # Only the first native session writes and seals the compiled world.
        memory_file("startup.mjb") as model,
    ):
        yield StartupInputs(config, model, navigation)

"""Compare generated RMUC launch inputs, without starting drivers or executing launch files."""

import argparse
import ast
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import yaml


def checked_path(prefix, path):
    actual = path.resolve(strict=True)
    # colcon --symlink-install links back into the selected workspace, not another overlay.
    if not any(
        actual.is_relative_to(p)
        for p in (prefix.resolve(), prefix.resolve().parent / "src")
    ):
        raise ValueError(f"{path} resolves outside selected workspace: {actual}")
    return path


def resource(prefix, package, relative):
    return checked_path(prefix, prefix / package / "share" / package / relative)


def flatten(tree):
    fields = {}

    def visit(path, node):
        if isinstance(node, dict) and node:
            for key, value in node.items():
                visit((*path, key), value)
        else:
            key = ".".join(path)
            if not key or key in fields:
                raise ValueError(f"empty or duplicate parameter {key}")
            fields[key] = node

    visit((), tree)
    return fields


def kind(value):
    if isinstance(value, list):
        return [kind(x) for x in value]
    return type(value).__name__


DEADZONE = "controller_server.ros__parameters.FollowPath.deadzone_speed_threshold"


def compare(formal, current, declared_deadzone=None):
    if declared_deadzone is not None and (
        not math.isfinite(declared_deadzone) or declared_deadzone < 0
    ):
        raise ValueError("expected a nonnegative finite MPC deadzone")
    if not formal:
        raise ValueError("no reference inputs")
    rows = []
    for key in sorted(formal.keys() | current.keys()):
        a, b = formal.get(key), current.get(key)
        if key not in current:
            category = "missing"
        elif key in formal and kind(a) != kind(b):
            category = "type"
        elif key in formal and a == b:
            category = "same-input"
        elif key.endswith(
            (
                ".ros__parameters.use_sim_time",
                ".ros__parameters.yaml_filename",
                ".ros__parameters.target_pcd_file",
                ".rog_map.projection.prior_map.yaml_path",
                ".FollowPath.performance.mpc_csv_path",
                ".ros__parameters.results.path",
            )
        ):
            category = "environment"
        elif (
            key == DEADZONE
            and key in formal
            and declared_deadzone is not None
            and declared_deadzone == b
        ):
            category = "experiment"
        elif key not in formal:
            category = "extra"
        else:
            category = "unauthorized"
        rows.append(
            dict(
                field=key,
                category=category,
                formal=a,
                current=b,
                formal_type=kind(a) if key in formal else "absent",
                current_type=kind(b) if key in current else "absent",
            )
        )
    return rows


def literals(path, call_name):
    # Refuse to guess if an input switches from a literal to an expression.
    result = {}
    for call in ast.walk(ast.parse(path.read_text())):
        if (
            not isinstance(call, ast.Call)
            or not call.args
            or ast.unparse(call.func).split(".")[-1] != call_name
        ):
            continue
        if not isinstance(call.args[0], ast.Constant):
            continue
        key = call.args[0].value
        if call_name == "declare_parameter":
            value = call.args[1] if len(call.args) > 1 else None
        else:
            value = next(
                (k.value for k in call.keywords if k.arg == "default_value"), None
            )
        if isinstance(value, ast.Constant):
            result[key] = value.value
    return result


def launch_literal(path, name):
    values = [
        val
        for node in ast.walk(ast.parse(path.read_text()))
        if isinstance(node, ast.Dict)
        for key, val in zip(node.keys, node.values)
        if isinstance(key, ast.Constant) and key.value == name
    ]
    if len(values) != 1 or not isinstance(values[0], ast.Constant):
        raise ValueError(f"{path}: unresolved launch argument {name}")
    return values[0].value


def audit(prefix, run, declared_deadzone=None):
    sources = {}

    def source(path):
        sources[str(path)] = {
            "resolved": str(path.resolve(strict=True)),
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        }
        return path

    def installed(pkg, name):
        return source(resource(prefix, pkg, name))

    def defaults(pkg, name):
        return literals(installed(pkg, "launch/" + name), "DeclareLaunchArgument")

    single_path = installed(
        "point_lio", "launch/single_livox_pointlio_intra_process.launch.py"
    )
    single = literals(single_path, "DeclareLaunchArgument")
    nav = defaults("navi2", "navigation2.launch.py")
    nested = defaults("navi2", "navigation_launch.py")
    bridge = defaults("ros2_libxr", "ros2_libxr_launch.py")
    launch = installed("point_lio", "launch/livox_pointlio_intra_process.launch.py")
    installed("icp_relocalization", "launch/gicp_relocalization.launch.py")
    if "chassis.enabled" not in launch.read_text():
        raise ValueError("cannot establish chassis.enabled override")
    rows = []
    for pkg, relative, generated in [
        ("point_lio", "config/mid360.yaml", "point-lio.yaml"),
        ("icp_relocalization", "config/gicp_relocalization.yaml", "gicp.yaml"),
        ("navi2", "params/sentry1.yaml", "navigation.yaml"),
    ]:
        path = installed(pkg, relative)
        sample = source(run / generated)
        raw = flatten(yaml.safe_load(path.read_text()))
        formal = raw.copy()
        current = flatten(yaml.safe_load(sample.read_text()))
        overrides = {}
        if pkg == "point_lio":
            overrides["/**.ros__parameters.chassis.enabled"] = yaml.safe_load(
                single["chassis_enabled"]
            )
            overrides["/**.ros__parameters.common.imu_topic"] = launch_literal(
                single_path, "pointlio_imu_topic"
            )
        formal.update(overrides)
        for row in compare(
            formal, current, declared_deadzone if pkg == "navi2" else None
        ):
            key = row["field"]
            row.update(
                package=pkg,
                file_value=raw.get(key),
                formal_source=str(path),
                current_source=str(sample),
                launch_override=(
                    [str(single_path), str(launch)] if key in overrides else None
                ),
            )
            rows.append(row)
    candidates = list(
        (prefix / "sentry_simulation").glob(
            "lib/python*/site-packages/sentry_simulation/cmd_vel_adapter.py"
        )
    )
    if len(candidates) != 1:
        raise ValueError("expected a unique installed legacy adapter")
    adapter = source(checked_path(prefix, candidates[0]))
    legacy = literals(adapter, "declare_parameter")
    formal = {
        k: yaml.safe_load(bridge[k])
        for k in (
            "cmd_topic",
            "command_timeout",
            "odom_topic",
            "odom_frame",
            "chassis_frame",
            "odom_timeout",
            "rotate_latency",
            "chassis_yaw_offset",
        )
    }
    current = {
        "cmd_topic": legacy["input_topic"],
        "command_timeout": legacy["command_timeout"],
    }
    for row in compare(formal, current):
        row.update(
            package="ros2_libxr",
            formal_source="ros2_libxr_launch.py",
            current_source=str(adapter),
        )
        rows.append(row)
    return dict(
        declared_deadzone=declared_deadzone,
        sources=sources,
        rows=rows,
        counts=dict(Counter(r["category"] for r in rows)),
        remap_defaults={
            "controller_odom_topic": dict(
                formal=nav["controller_odom_topic"],
                current=nested["controller_odom_topic"],
            )
        },
        unverified=[
            "live node parameters and undeclared defaults",
            "effective TF and remappings",
            "historical build correspondence",
        ],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", type=Path)
    parser.add_argument("run", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument(
        "--declared-deadzone",
        type=float,
        help="audit annotation only; not proof of an active experiment",
    )
    args = parser.parse_args()
    result = audit(args.prefix.resolve(), args.run.resolve(), args.declared_deadzone)
    with args.report.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(result["counts"], "unverified:", result["unverified"])
    return int(
        bool(result["unverified"])
        or any(
            c not in ("same-input", "environment", "experiment")
            for c in result["counts"]
        )
    )


if __name__ == "__main__":
    raise SystemExit(main())

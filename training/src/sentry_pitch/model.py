"""Build directly from public CAD/MJCF. No navigation generator or firmware lookup."""

import xml.etree.ElementTree as ET
from copy import deepcopy
from pathlib import Path

import mujoco
import numpy as np

from .config import digest, json_write, validate_robot


def build_model(robot, directory):
    validate_robot(robot)
    assets = Path(robot["assets"]).resolve(strict=True)
    template = assets / robot["template"]
    root = ET.parse(template).getroot()
    if root.findall(".//include"):
        raise ValueError("Public model must be self-contained (no implicit includes)")
    root.set("model", "sentry_pitch_fixed_base")
    world = root.find("worldbody")
    if world is None:
        raise ValueError("Public model is missing worldbody")
    body = deepcopy(world.find("body[@name='chassis_turntable']"))
    if body is None:
        raise ValueError("Public model is missing the chassis body")
    world.clear()
    world.append(body)
    for name in ("keyframe", "equality", "actuator", "sensor"):
        element = root.find(name)
        if element is not None:
            root.remove(element)
    sources = [template, assets / robot["urdf"]]
    asset = root.find("asset")
    if asset is None:
        raise ValueError("Public model is missing mesh assets")
    for element in list(asset):
        if element.tag == "mesh":
            filename = element.get("file")
            if not filename:
                asset.remove(element)
                continue
            path = (assets / filename).resolve(strict=True)
            if not path.is_relative_to(assets):
                raise ValueError("Mesh escapes explicitly supplied public assets")
            element.set("file", str(path))
            sources.append(path)
    # Map the CAD unfolded fixture into actual constraints. Every non-Pitch
    # degree of freedom remains in the plant and its residual is measured.
    calibration = robot["calibration"]
    fixed = calibration["fixed_joints"]
    equality = ET.SubElement(root, "equality")
    ET.SubElement(
        equality,
        "weld",
        name="bench_base",
        body1="chassis_turntable",
        solref="0.002 1",
        solimp="0.999 0.9999 0.0001",
    )
    for joint in world.findall(".//joint"):
        joint_name = joint.get("name")
        if joint_name is None:
            raise ValueError("Every fixture joint must have an explicit name")
        if joint_name == robot["joint"]:
            values = [
                calibration["cad_zero_rad"] + x / calibration["joint_sign"]
                for x in robot["protection_rad"]
            ]
            joint.set("range", " ".join(map(str, sorted(values))))
            continue
        ET.SubElement(
            equality,
            "joint",
            name="bench_" + joint_name,
            joint1=joint_name,
            polycoef=f"{fixed.get(joint_name, 0.0)} 0 0 0 0",
            solref="0.002 1",
            solimp="0.999 0.9999 0.0001",
        )
    actuator = ET.SubElement(root, "actuator")
    ET.SubElement(
        actuator,
        "motor",
        name=robot["actuator"],
        joint=robot["joint"],
        ctrllimited="true",
        ctrlrange="-2 2",
        forcelimited="true",
        forcerange="-2 2",
    )
    sensor = ET.SubElement(root, "sensor")
    ET.SubElement(
        sensor, "framequat", name="gimbal_imu_quat", objtype="site", objname=robot["imu_site"]
    )
    ET.SubElement(sensor, "gyro", name="gimbal_imu_gyro", site=robot["imu_site"])
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", str(robot["dt_s"]))
    ET.SubElement(option, "flag", contact="disable")
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / "pitch_fixed_base.xml"
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    model = mujoco.MjModel.from_xml_path(str(path))
    qpos = model.qpos0.copy()
    for name, value in fixed.items():
        qpos[model.joint(name).qposadr[0]] = value
    qpos[model.joint(robot["joint"]).qposadr[0]] = calibration["cad_zero_rad"]
    # The weld's reference is the original base pose. Scalar equality joints
    # prescribe fixture angles independently of keyframes.
    keys = ET.SubElement(root, "keyframe")
    ET.SubElement(keys, "key", name="bench_unfolded", qpos=" ".join(map(str, qpos)))
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    meta = {
        "schema": 1,
        "calibration": calibration,
        "model_sha256": digest(path),
        "public_inputs": {str(p): digest(p) for p in sources},
        "robot": robot,
        "independent": True,
    }
    json_write(directory / "pitch_model.json", meta)
    return path, meta


def load_plant(path, robot):
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    return (
        model,
        data,
        int(model.joint(robot["joint"]).qposadr[0]),
        int(model.joint(robot["joint"]).dofadr[0]),
    )


def sensor_truth(model, data, robot):
    calibration = robot["calibration"]
    joint = model.joint(robot["joint"])
    q = calibration["joint_sign"] * (data.qpos[joint.qposadr[0]] - calibration["cad_zero_rad"])
    v = calibration["joint_sign"] * data.qvel[joint.dofadr[0]]
    # Read the actual current site rotation, after mj_forward, not stale xquat.
    rotation = data.site_xmat[model.site(robot["imu_site"]).id].reshape(3, 3)
    pitch = np.arctan2(-rotation[2, 0], np.hypot(rotation[0, 0], rotation[1, 0]))
    theta = calibration["control_pitch_sign"] * pitch
    angular = np.zeros(6)
    mujoco.mj_objectVelocity(
        model, data, mujoco.mjtObj.mjOBJ_SITE, model.site(robot["imu_site"]).id, angular, 1
    )
    roll = np.arctan2(rotation[2, 1], rotation[2, 2])
    world_rate = calibration["control_pitch_sign"] * angular[1] * np.cos(roll) + angular[
        2
    ] * np.sin(roll)
    return np.array([theta, q, world_rate, v])


def preflight(path, robot):
    model, data, qadr, vadr = load_plant(path, robot)
    calibration = robot["calibration"]
    origin = data.qpos.copy()
    samples = []
    offsets = []
    for q in np.linspace(robot["reference_rad"][0], robot["reference_rad"][1], 9):
        data.qpos[:] = origin
        data.qpos[qadr] = calibration["cad_zero_rad"] + q / calibration["joint_sign"]
        data.qvel[:] = 0
        mujoco.mj_forward(model, data)
        truth = sensor_truth(model, data, robot)
        offsets.append(float(truth[0] - q))
        samples.append(
            {
                "q_joint_rad": float(q),
                "theta_rad": float(truth[0]),
                "static_gravity_nm": float(calibration["joint_sign"] * data.qfrc_bias[vadr]),
            }
        )
    data.qpos[:] = origin
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)
    dense = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, dense)
    effective = float(dense[vadr, vadr])
    accel = []
    for torque in (-0.2, 0.0, 0.2):
        data.qpos[:] = origin
        data.qvel[:] = 0
        data.ctrl[0] = calibration["joint_sign"] * torque
        mujoco.mj_forward(model, data)
        accel.append(float(calibration["joint_sign"] * data.qacc[vadr]))
    # No controller and no qpos overrides: genuinely integrate the constrained plant.
    data.qpos[:] = origin
    data.qvel[:] = 0
    data.ctrl[:] = 0
    fixed_ids = [
        int(model.joint(i).qposadr[0])
        for i in range(model.njnt)
        if model.joint(i).name != robot["joint"] and model.jnt_type[i] != 0
    ]
    residual = 0.0
    base_translation = base_rotation = 0.0
    base_joint = next(i for i in range(model.njnt) if model.jnt_type[i] == 0)
    base_adr = model.jnt_qposadr[base_joint]
    for _ in range(100):
        mujoco.mj_step(model, data)
        residual = max(residual, float(np.max(abs(data.qpos[fixed_ids] - origin[fixed_ids]))))
        base_translation = max(
            base_translation,
            float(
                np.linalg.norm(data.qpos[base_adr : base_adr + 3] - origin[base_adr : base_adr + 3])
            ),
        )
        cosine = np.clip(
            abs(
                np.dot(data.qpos[base_adr + 3 : base_adr + 7], origin[base_adr + 3 : base_adr + 7])
            ),
            0,
            1,
        )
        base_rotation = max(base_rotation, float(2 * np.arccos(cosine)))
    report = {
        "passed": bool(
            np.ptp(offsets) < 1e-6
            and abs(np.mean(offsets) - calibration["world_offset_rad"]) < 1e-6
            and accel[0] < accel[1] < accel[2]
            and residual < 0.001
            and base_translation < 0.001
            and base_rotation < 0.001
            and np.isfinite(effective)
            and effective > 0
        ),
        "hardware_calibrated": False,
        "b_cal_rad": float(np.mean(offsets)),
        "coordinate_residual_rad": float(np.ptp(offsets)),
        "effective_inertia_kg_m2": effective,
        "small_torque_accelerations_rad_s2": accel,
        "zero_torque_motion_rad": float(data.qpos[qadr] - origin[qadr]),
        "max_fixed_motion_rad": residual,
        "max_base_translation_m": base_translation,
        "max_base_rotation_rad": base_rotation,
        "gravity_samples": samples,
        "mujoco_version": mujoco.__version__,
    }
    if not report["passed"]:
        raise ValueError(f"Pitch preflight failed: {report}")
    return report

#!/usr/bin/env python3
"""Build a MuJoCo MJCF dynamic model from the sentry_real CAD URDF/meshes.

Preserves every CAD link mass, center of mass, full 3x3 inertia tensor, joint
origin, joint axis, and mimic coupling from:
  /home/wanqiq/Sentry/navi_minco_bit_jazzy/src/nav-simulation/
    sentry_simulation/resource/models/sentry_real/360_asm.urdf

Key conventions aligned with sentry_real/model.sdf and PLDX_Template_mc02:
  - World frame: +X forward (navigation front), +Y left, +Z up.
  - 360_base is rotated -pi/4 around Z so the CAD +X/+Y diagonal aligns with
    chassis/navigation +X.
  - Unfolded normal pose:
      360_ref_ref1_frame (big yaw) = +pi/4 rad  -> yaw_base +X faces chassis +X
      yaw_joint1         (sm yaw)  =  0.0 rad
      yaw_joint2/3/4     (fold)    = -1.6 rad   (coupled via MuJoCo equality)
      yaw_joint5         (pitch)   = +1.6 rad   -> small_pitch barrel horizontal
  - Chassis sits on a driven Z-hinge turntable (chassis_yaw) so small-top
    (小陀螺) chassis rotation can be tested dynamically while keeping full 3D
    multi-body dynamics, gravity, and dual-yaw offset inertial coupling active.
"""

from __future__ import annotations

from slope_terrain import DEFAULT_TERRAIN

import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET


DEFAULT_MODEL_DIR = Path(
    "/home/wanqiq/Sentry/navi_minco_bit_jazzy/src/nav-simulation/"
    "sentry_simulation/resource/models/sentry_real"
)
DEFAULT_OUTPUT = Path(__file__).resolve().parent / "assets" / "sentry_real.xml"

# Visual palette tuned for clear mechanical readability in MuJoCo.
LINK_MATERIALS: dict[str, tuple[str, str, float, float]] = {
    # name: (rgba, specular_str, shininess, reflectance)
    "360_base": ("0.27 0.31 0.34 1", "0.35", 0.45, 0.05),
    "RF_Wheel": ("0.15 0.17 0.19 1", "0.20", 0.25, 0.00),
    "LF_Wheel": ("0.15 0.17 0.19 1", "0.20", 0.25, 0.00),
    "LB_Wheel": ("0.15 0.17 0.19 1", "0.20", 0.25, 0.00),
    "RB_Wheel": ("0.15 0.17 0.19 1", "0.20", 0.25, 0.00),
    "yaw_base": ("0.18 0.44 0.54 1", "0.40", 0.50, 0.06),      # Steel-teal Big Yaw
    "yaw_link1": ("0.84 0.46 0.16 1", "0.42", 0.50, 0.06),     # Warm amber Small Yaw base
    "big_pitch": ("0.68 0.73 0.76 1", "0.45", 0.55, 0.08),     # Linkage bar
    "yaw_link3": ("0.68 0.73 0.76 1", "0.45", 0.55, 0.08),     # Linkage coupler
    "yaw_link4": ("0.80 0.40 0.14 1", "0.42", 0.50, 0.06),     # Small Yaw arm
    "small_pitch": ("0.88 0.68 0.20 1", "0.48", 0.60, 0.10),   # Matte gold Small Gimbal/Barrel
    "MID360": ("0.18 0.21 0.24 1", "0.55", 0.70, 0.12),        # Dark metallic MID360 LiDAR
}

# Normal unfolded pose (matches FOLDING_TEST.md and cad-model.md).
NORMAL_POSE = {
    "360_joint1": 0.0,
    "360_joint2": 0.0,
    "360_joint3": 0.0,
    "360_joint4": 0.0,
    "360_ref_ref1_frame": math.pi / 4.0,
    "yaw_joint1": 0.0,
    "yaw_joint2": -1.6,
    "yaw_joint3": -1.6,
    "yaw_joint4": -1.6,
    "yaw_joint5": 1.6,
}


def parse_urdf(urdf_path: Path):
    root = ET.parse(urdf_path).getroot()
    links = {el.get("name"): el for el in root.findall("link")}
    joints = {el.get("name"): el for el in root.findall("joint")}
    children_by_parent: dict[str, list[ET.Element]] = {}
    for j in root.findall("joint"):
        parent_name = j.find("parent").get("link")
        children_by_parent.setdefault(parent_name, []).append(j)
    return links, joints, children_by_parent


def resolve_mesh_file(model_dir: Path, urdf_filename: str, use_decimated: bool) -> Path:
    rel = Path(urdf_filename)
    if use_decimated:
        decimated = model_dir / "meshes" / "folding" / rel.name
        if decimated.exists():
            return decimated.resolve()
    return (model_dir / rel).resolve()


def _fmt_vec(vals) -> str:
    return " ".join(f"{float(v):.10g}" for v in vals)


def add_inertial(body_el: ET.Element, link_el: ET.Element) -> None:
    iner = link_el.find("inertial")
    if iner is None:
        return
    origin = iner.find("origin")
    xyz = origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
    mass = iner.find("mass").get("value")
    iv = iner.find("inertia").attrib
    # MuJoCo fullinertia order: M(1,1) M(2,2) M(3,3) M(1,2) M(1,3) M(2,3)
    fullinertia = " ".join(
        [iv["ixx"], iv["iyy"], iv["izz"], iv["ixy"], iv["ixz"], iv["iyz"]]
    )
    ET.SubElement(
        body_el,
        "inertial",
        pos=xyz,
        mass=mass,
        fullinertia=fullinertia,
    )


def add_visual_geom(body_el: ET.Element, link_name: str, mesh_name: str) -> None:
    ET.SubElement(
        body_el,
        "geom",
        name=f"{link_name}_visual",
        type="mesh",
        mesh=mesh_name,
        material=f"mat_{link_name}",
        contype="0",
        conaffinity="0",
        group="0",
    )


def build_mjcf(
    model_dir: Path = DEFAULT_MODEL_DIR,
    output_path: Path = DEFAULT_OUTPUT,
    use_decimated: bool = True,
) -> Path:
    urdf_path = model_dir / "360_asm.urdf"
    if not urdf_path.exists():
        raise FileNotFoundError(f"URDF not found: {urdf_path}")

    links, joints, children_by_parent = parse_urdf(urdf_path)

    mujoco = ET.Element("mujoco", model="sentry_real_patrol")
    ET.SubElement(
        mujoco,
        "compiler",
        angle="radian",
        inertiafromgeom="false",
        autolimits="true",
    )
    ET.SubElement(
        mujoco,
        "option",
        timestep="0.0005",
        gravity="0 0 -9.81",
        integrator="RK4",
        iterations="80",
        tolerance="1e-9",
    )
    ET.SubElement(mujoco, "size", njmax="200", nconmax="100")

    visual = ET.SubElement(mujoco, "visual")
    ET.SubElement(
        visual,
        "global",
        azimuth="140",
        elevation="-26",
        offwidth="1920",
        offheight="1080",
    )
    ET.SubElement(visual, "scale", forcewidth="0.04", framewidth="0.015", framelength="0.22")
    ET.SubElement(
        visual,
        "headlight",
        diffuse="0.55 0.58 0.62",
        ambient="0.32 0.34 0.36",
        specular="0.25 0.25 0.25",
    )
    ET.SubElement(visual, "rgba", haze="0.11 0.14 0.17 1")

    # Assets: skybox, checkered arena floor, link materials, STL meshes
    asset = ET.SubElement(mujoco, "asset")
    ET.SubElement(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1="0.14 0.18 0.23",
        rgb2="0.06 0.08 0.11",
        width="512",
        height="512",
    )
    ET.SubElement(
        asset,
        "texture",
        name="tex_floor",
        type="2d",
        builtin="checker",
        rgb1="0.16 0.19 0.22",
        rgb2="0.21 0.25 0.29",
        mark="edge",
        markrgb="0.30 0.36 0.42",
        width="512",
        height="512",
    )
    ET.SubElement(
        asset,
        "material",
        name="mat_floor",
        texture="tex_floor",
        texrepeat="20 20",
        texuniform="true",
        reflectance="0.08",
        specular="0.15",
        shininess="0.2",
    )
    ET.SubElement(asset, "material", name="mat_turntable", rgba="0.22 0.26 0.30 0.55")
    ET.SubElement(asset, "material", name="mat_front_arrow", rgba="0.25 0.85 0.55 0.95")

    for lname, (rgba, spec, shin, refl) in LINK_MATERIALS.items():
        ET.SubElement(
            asset,
            "material",
            name=f"mat_{lname}",
            rgba=rgba,
            specular=spec,
            shininess=str(shin),
            reflectance=str(refl),
        )

    mesh_map: dict[str, str] = {}
    for lname, link_el in links.items():
        vis = link_el.find("visual")
        if vis is None:
            continue
        mesh_el = vis.find("geometry/mesh")
        if mesh_el is None or not mesh_el.get("filename"):
            continue
        mesh_path = resolve_mesh_file(model_dir, mesh_el.get("filename"), use_decimated)
        mname = f"mesh_{lname}"
        ET.SubElement(asset, "mesh", name=mname, file=str(mesh_path))
        mesh_map[lname] = mname

    # Worldbody
    worldbody = ET.SubElement(mujoco, "worldbody")
    ET.SubElement(
        worldbody,
        "light",
        name="key_light",
        pos="1.6 1.2 2.8",
        dir="-0.45 -0.35 -0.82",
        diffuse="0.88 0.88 0.86",
        specular="0.35 0.35 0.35",
        castshadow="true",
    )
    ET.SubElement(
        worldbody,
        "light",
        name="fill_light",
        pos="-1.8 -1.4 2.0",
        dir="0.55 0.45 -0.70",
        diffuse="0.40 0.46 0.52",
        specular="0.10 0.10 0.10",
        castshadow="false",
    )
    ET.SubElement(
        worldbody,
        "geom",
        name="floor",
        type="plane",
        pos="0 0 0",
        size="20 20 0.05",
        material="mat_floor",
        contype="0",
        conaffinity="0",
    )

    DEFAULT_TERRAIN.add_visuals(asset, worldbody)

    # Subtle world-frame reference axes on the floor (+X forward red, +Y left green)
    ET.SubElement(
        worldbody,
        "geom",
        name="world_x_axis",
        type="capsule",
        fromto="0.45 0 0.002 1.05 0 0.002",
        size="0.006",
        rgba="0.90 0.30 0.30 0.85",
        contype="0",
        conaffinity="0",
    )
    ET.SubElement(
        worldbody,
        "geom",
        name="world_y_axis",
        type="capsule",
        fromto="0 0.45 0.002 0 1.05 0.002",
        size="0.006",
        rgba="0.28 0.82 0.45 0.85",
        contype="0",
        conaffinity="0",
    )

    # Fixed camera presets
    ET.SubElement(
        worldbody,
        "camera",
        name="iso",
        pos="1.05 -0.95 0.85",
        xyaxes="0.67 0.74 0.00 -0.34 0.31 0.89",
    )
    ET.SubElement(
        worldbody,
        "camera",
        name="top",
        pos="0.0 0.0 2.05",
        xyaxes="0.0 -1.0 0.0 1.0 0.0 0.0",
    )
    ET.SubElement(
        worldbody,
        "camera",
        name="side",
        pos="0.05 -1.15 0.30",
        xyaxes="1.0 0.0 0.0 0.0 0.05 1.0",
    )

    # Chassis turntable: z=0.037 m matches sentry_real/README.md spawn height so wheels
    # touch the z=0 plane cleanly; rotates around world +Z for 小陀螺 spin mode.
    turntable = ET.SubElement(worldbody, "body", name="chassis_turntable", pos="0 0 0.037")
    ET.SubElement(
        turntable,
        "inertial",
        pos="0 0 0",
        mass="0.01",
        diaginertia="1e-4 1e-4 1e-4",
    )
    # Six-DOF floating chassis: the Omni torque controller drives translation and
    # yaw, while an analytic four-point wheel-ground contact supplies normal and
    # friction forces (see chassis_motion.py).
    ET.SubElement(turntable, "freejoint", name="chassis_free")
    # Subtle navigation +X arrow indicator on the chassis base ring
    ET.SubElement(
        turntable,
        "geom",
        name="chassis_front_indicator",
        type="capsule",
        fromto="0.33 0 -0.025 0.46 0 -0.025",
        size="0.007",
        material="mat_front_arrow",
        contype="0",
        conaffinity="0",
    )
    ET.SubElement(
        turntable,
        "site",
        name="chassis_imu",
        pos="0 0 0.04",
        size="0.005",
        rgba="0.25 0.85 0.55 0.0",
    )

    # 360_base rotated -45 deg around Z so CAD +X/+Y diagonal aligns with navigation +X
    base_body = ET.SubElement(
        turntable,
        "body",
        name="360_base",
        pos="0 0 0",
        euler=f"0 0 {-math.pi / 4.0:.16f}",
    )
    add_inertial(base_body, links["360_base"])
    add_visual_geom(base_body, "360_base", mesh_map["360_base"])

    # Four omni wheels
    for jname, child_name in [
        ("360_joint1", "RF_Wheel"),
        ("360_joint2", "LF_Wheel"),
        ("360_joint3", "LB_Wheel"),
        ("360_joint4", "RB_Wheel"),
    ]:
        j = joints[jname]
        origin = j.find("origin")
        axis = j.find("axis").get("xyz")
        wbody = ET.SubElement(base_body, "body", name=child_name, pos=origin.get("xyz"))
        add_inertial(wbody, links[child_name])
        ET.SubElement(
            wbody,
            "joint",
            name=jname,
            type="hinge",
            axis=axis,
            limited="false",
            damping="0.02",
        )
        add_visual_geom(wbody, child_name, mesh_map[child_name])

    # Big Yaw (360_ref_ref1_frame -> elides massless 360_ref_ref1 -> yaw_base)
    j_big = joints["360_ref_ref1_frame"]
    yaw_base = ET.SubElement(
        base_body,
        "body",
        name="yaw_base",
        pos=j_big.find("origin").get("xyz"),
    )
    add_inertial(yaw_base, links["yaw_base"])
    ET.SubElement(
        yaw_base,
        "joint",
        name="360_ref_ref1_frame",
        type="hinge",
        axis=j_big.find("axis").get("xyz"),
        limited="false",
        damping="0.02",
        armature="0.002",
    )
    add_visual_geom(yaw_base, "yaw_base", mesh_map["yaw_base"])
    # Virtual DM-IMU-L1 mounted on Big Yaw rotating frame (ADR 0001)
    ET.SubElement(
        yaw_base,
        "site",
        name="big_yaw_imu",
        pos="0 0 0.06",
        size="0.005",
        rgba="0.20 0.85 0.95 0.0",
    )

    # MID360 rigidly fixed on yaw_base (same as FOLDING_TEST.md / cad-model.md)
    j_lidar = joints["yaw_joint6"]
    mid360 = ET.SubElement(
        yaw_base,
        "body",
        name="MID360",
        pos=j_lidar.find("origin").get("xyz"),
    )
    add_inertial(mid360, links["MID360"])
    add_visual_geom(mid360, "MID360", mesh_map["MID360"])

    # Small Yaw (yaw_joint1 -> yaw_link1), exact 57.82073 mm horizontal offset!
    j_syaw = joints["yaw_joint1"]
    yaw_link1 = ET.SubElement(
        yaw_base,
        "body",
        name="yaw_link1",
        pos=j_syaw.find("origin").get("xyz"),
    )
    add_inertial(yaw_link1, links["yaw_link1"])
    # Mechanical stop ±42 deg (slightly outside sentry.yaml ±40 deg / patrol ±35 deg)
    ET.SubElement(
        yaw_link1,
        "joint",
        name="yaw_joint1",
        type="hinge",
        axis=j_syaw.find("axis").get("xyz"),
        limited="true",
        range=f"{-math.radians(42.0):.8f} {math.radians(42.0):.8f}",
        damping="0.005",
        armature="0.001",
    )
    add_visual_geom(yaw_link1, "yaw_link1", mesh_map["yaw_link1"])

    # Folding linkage branch 1: yaw_joint2 -> big_pitch -> yaw_joint3 -> yaw_link3
    j_fold = joints["yaw_joint2"]
    big_pitch = ET.SubElement(
        yaw_link1,
        "body",
        name="big_pitch",
        pos=j_fold.find("origin").get("xyz"),
    )
    add_inertial(big_pitch, links["big_pitch"])
    ET.SubElement(
        big_pitch,
        "joint",
        name="yaw_joint2",
        type="hinge",
        axis=j_fold.find("axis").get("xyz"),
        limited="true",
        range="-1.65 0.05",
        damping="0.05",
        armature="0.005",
    )
    add_visual_geom(big_pitch, "big_pitch", mesh_map["big_pitch"])

    j_mimic3 = joints["yaw_joint3"]
    yaw_link3 = ET.SubElement(
        big_pitch,
        "body",
        name="yaw_link3",
        pos=j_mimic3.find("origin").get("xyz"),
    )
    add_inertial(yaw_link3, links["yaw_link3"])
    ET.SubElement(
        yaw_link3,
        "joint",
        name="yaw_joint3",
        type="hinge",
        axis=j_mimic3.find("axis").get("xyz"),
        limited="false",
        damping="0.001",
    )
    add_visual_geom(yaw_link3, "yaw_link3", mesh_map["yaw_link3"])

    # Folding linkage branch 2: yaw_joint4 (mimics yaw_joint2) -> yaw_link4 -> yaw_joint5 -> small_pitch
    j_mimic4 = joints["yaw_joint4"]
    yaw_link4 = ET.SubElement(
        yaw_link1,
        "body",
        name="yaw_link4",
        pos=j_mimic4.find("origin").get("xyz"),
    )
    add_inertial(yaw_link4, links["yaw_link4"])
    ET.SubElement(
        yaw_link4,
        "joint",
        name="yaw_joint4",
        type="hinge",
        axis=j_mimic4.find("axis").get("xyz"),
        limited="false",
        damping="0.002",
    )
    add_visual_geom(yaw_link4, "yaw_link4", mesh_map["yaw_link4"])

    j_pitch = joints["yaw_joint5"]
    small_pitch = ET.SubElement(
        yaw_link4,
        "body",
        name="small_pitch",
        pos=j_pitch.find("origin").get("xyz"),
    )
    add_inertial(small_pitch, links["small_pitch"])
    # Range [-0.05, 2.25] rad allows folded (0), horizontal (+1.6), patrol ±20°
    # ([1.251, 1.949]), and full pitch up (+1.0 rad -> 0.6 rad).
    ET.SubElement(
        small_pitch,
        "joint",
        name="yaw_joint5",
        type="hinge",
        axis=j_pitch.find("axis").get("xyz"),
        limited="true",
        range="-0.05 2.25",
        damping="0.01",
        armature="0.001",
    )
    add_visual_geom(small_pitch, "small_pitch", mesh_map["small_pitch"])

    # Virtual BMI088 IMU on small_pitch (local +X forward, +Y left, +Z up)
    ET.SubElement(
        small_pitch,
        "site",
        name="gimbal_imu",
        pos="0.03 0.042 0.0",
        size="0.005",
        rgba="0.98 0.80 0.20 0.0",
    )
    # Barrel boresight sites along small_pitch +X (y=0.042 aligns with yaw_link1 center plane)
    ET.SubElement(
        small_pitch,
        "site",
        name="boresight_origin",
        pos="0.05 0.042 0.008",
        size="0.004",
        rgba="1.0 0.45 0.15 0.0",
    )
    ET.SubElement(
        small_pitch,
        "site",
        name="muzzle_tip",
        pos="0.228 0.042 0.008",
        size="0.0045",
        rgba="1.0 0.30 0.18 0.95",
    )

    # Native MuJoCo equality constraints replicating URDF <mimic joint="yaw_joint2" multiplier="1"/>
    equality = ET.SubElement(mujoco, "equality")
    ET.SubElement(
        equality,
        "joint",
        name="mimic_yaw_joint3",
        joint1="yaw_joint3",
        joint2="yaw_joint2",
        polycoef="0 1 0 0 0",
        solref="0.002 1",
        solimp="0.99 0.999 0.001",
    )
    ET.SubElement(
        equality,
        "joint",
        name="mimic_yaw_joint4",
        joint1="yaw_joint4",
        joint2="yaw_joint2",
        polycoef="0 1 0 0 0",
        solref="0.002 1",
        solimp="0.99 0.999 0.001",
    )

    # Actuators
    actuator = ET.SubElement(mujoco, "actuator")
    # Wheel torque motors: chassis_motion.py closes the velocity/omega/wheel-speed
    # loops and writes output-side torque (M3508 peak ~4.93 N*m).
    for idx, jname in enumerate(("360_joint1", "360_joint2", "360_joint3", "360_joint4"), start=1):
        ET.SubElement(
            actuator,
            "motor",
            name=f"wheel_torque_{idx}",
            joint=jname,
            ctrllimited="true",
            ctrlrange="-4.93 4.93",
        )
    # Direct torque motors for gimbal control loop (matches firmware Motor::ControlMode::MODE_TORQUE)
    ET.SubElement(
        actuator,
        "motor",
        name="motor_big_yaw",
        joint="360_ref_ref1_frame",
        ctrllimited="true",
        ctrlrange="-12.0 12.0",
    )
    ET.SubElement(
        actuator,
        "motor",
        name="motor_small_yaw",
        joint="yaw_joint1",
        ctrllimited="true",
        ctrlrange="-2.223 2.223",
    )
    ET.SubElement(
        actuator,
        "motor",
        name="motor_fold",
        joint="yaw_joint2",
        ctrllimited="true",
        ctrlrange="-15.0 15.0",
    )
    ET.SubElement(
        actuator,
        "motor",
        name="motor_pitch",
        joint="yaw_joint5",
        ctrllimited="true",
        ctrlrange="-10.0 10.0",
    )

    # Sensors: virtual IMUs + joint encoders
    sensor = ET.SubElement(mujoco, "sensor")
    ET.SubElement(sensor, "framequat", name="big_yaw_imu_quat", objtype="site", objname="big_yaw_imu")
    ET.SubElement(sensor, "gyro", name="big_yaw_imu_gyro", site="big_yaw_imu")
    ET.SubElement(sensor, "framequat", name="gimbal_imu_quat", objtype="site", objname="gimbal_imu")
    ET.SubElement(sensor, "gyro", name="gimbal_imu_gyro", site="gimbal_imu")
    ET.SubElement(sensor, "jointpos", name="enc_big_yaw_pos", joint="360_ref_ref1_frame")
    ET.SubElement(sensor, "jointvel", name="enc_big_yaw_vel", joint="360_ref_ref1_frame")
    ET.SubElement(sensor, "jointpos", name="enc_small_yaw_pos", joint="yaw_joint1")
    ET.SubElement(sensor, "jointvel", name="enc_small_yaw_vel", joint="yaw_joint1")
    ET.SubElement(sensor, "jointpos", name="enc_fold_pos", joint="yaw_joint2")
    ET.SubElement(sensor, "jointvel", name="enc_fold_vel", joint="yaw_joint2")
    ET.SubElement(sensor, "jointpos", name="enc_pitch_pos", joint="yaw_joint5")
    ET.SubElement(sensor, "jointvel", name="enc_pitch_vel", joint="yaw_joint5")

    # Keyframe: normal unfolded patrol-ready pose
    qpos_order = [
        "360_joint1",
        "360_joint2",
        "360_joint3",
        "360_joint4",
        "360_ref_ref1_frame",
        "yaw_joint1",
        "yaw_joint2",
        "yaw_joint3",
        "yaw_joint4",
        "yaw_joint5",
    ]
    keyframe = ET.SubElement(mujoco, "keyframe")
    # The free joint contributes 7 qpos (x y z qw qx qy qz); spawn just touching
    # the floor so the analytic contact settles under gravity on the first steps.
    free_qpos = (0.0, 0.0, 0.037, 1.0, 0.0, 0.0, 0.0)
    ET.SubElement(
        keyframe,
        "key",
        name="normal_unfolded",
        qpos=_fmt_vec((*free_qpos, *(NORMAL_POSE[name] for name in qpos_order))),
    )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(mujoco, space="  ")
    ET.ElementTree(mujoco).write(output_path, encoding="utf-8", xml_declaration=True)
    return output_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Build MuJoCo MJCF from sentry_real CAD model.")
    parser.add_argument("--model-dir", type=Path, default=DEFAULT_MODEL_DIR)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument(
        "--full-mesh",
        action="store_true",
        help="Use full 640k-triangle raw STL meshes instead of meshes/folding/ (~100k tris).",
    )
    args = parser.parse_args()
    out = build_mjcf(args.model_dir, args.output, use_decimated=not args.full_mesh)
    print(f"Generated MJCF: {out}")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Interactive MuJoCo 3D visualization of PLDX_Template_mc02 gimbal patrol mode
using the sentry_real CAD dynamic model.

Features:
  - Full rigid-body MuJoCo physics (1 kHz control, 2 kHz RK4 integration) using
    sentry_real's exact CAD inertias, 57.82 mm dual-yaw offset, and native
    equality mimic constraints for the folding parallel linkage.
  - Exact PLDX_Template_mc02 world-frame equal-speed patrol planner (Gimbal.hpp),
    production Small-Yaw FTSMC (YawSmc.hpp + sentry.yaml), Big-Yaw world SMC,
    rounded-triangle (trapezoidal-velocity) Pitch with coprime 1.15 s period,
    Pitch cascade PID + gravity compensation, and optional YawDisturbance
    inertial coupling feedforward.
  - 3D visual overlays in MuJoCo: world compass ring, Big Yaw heading arrow,
    ±35 deg Small Yaw mechanical sweep sector moving with Big Yaw, actual
    boresight laser beam, ideal target ghost ray, and 3D swept boresight trail.
  - Live in-window 2D telemetry plots (MjvFigure) & HUD readout (set_texts).
  - Chassis spin (小陀螺) toggle, including the firmware ROTOR_VARIABLE
    variable-speed profile, to verify world-frame compensation.
  - Headless snapshot & MP4 video rendering mode (--snapshot-dir / --render-video).
"""

from __future__ import annotations

import argparse
from collections import deque
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Optional

import mujoco
import numpy as np

from held_keys import HeldMovementKeys
from docked_viewer import launch_viewer

from build_mjcf import DEFAULT_MODEL_DIR, DEFAULT_OUTPUT, build_mjcf
from chassis_rotor import (
    ChassisRotorParam,
    VariableRotorProfile,
    load_chassis_rotor_config,
)
from patrol_controller import (
    DEFAULT_SENTRY_YAML,
    GimbalSimConfig,
    GimbalTelemetry,
    SentryPatrolController,
    load_config_from_sentry_yaml,
)


CHASSIS_SPIN_PRESETS = [0.0, 3.0, 6.0, -4.0]
PLAYBACK_SPEEDS = [0.25, 0.5, 1.0, 2.0]
CAMERA_MODES = ["Iso 3/4", "Top-Down Yaw", "Side Pitch", "Big-Yaw Frame"]
MOVE_PROFILE_CHOICES = ["none", "step", "square", "circle", "sine"]


class MoveProfile:
    """Deterministic world-frame velocity profiles for repeatable tests."""

    def __init__(self, name: str, speed_mps: float, duration_s: float):
        self.name = name
        self.speed_mps = float(speed_mps)
        self.duration_s = float(duration_s)

    def target(self, t_s: float) -> tuple[float, float]:
        if self.name == "none" or t_s >= self.duration_s:
            return 0.0, 0.0
        v = self.speed_mps
        if self.name == "step":
            phase = t_s % 6.0
            if 1.0 <= phase < 3.0:
                return v, 0.0
            if 4.0 <= phase < 6.0:
                return -v, 0.0
            return 0.0, 0.0
        if self.name == "square":
            phase = t_s % 8.0
            if phase < 2.0:
                return v, 0.0
            if phase < 4.0:
                return 0.0, v
            if phase < 6.0:
                return -v, 0.0
            return 0.0, -v
        if self.name == "circle":
            w = 2.0 * math.pi / 4.0
            return v * math.cos(w * t_s), v * math.sin(w * t_s)
        if self.name == "sine":
            w = 2.0 * math.pi / 4.0
            return v * math.sin(w * t_s), 0.0
        return 0.0, 0.0


class MovementRecorder:
    """CSV/summary recorder for the velocity-tracking performance run."""

    COLUMNS = (
        "t_s",
        "cmd_vx_world_mps",
        "cmd_vy_world_mps",
        "meas_vx_world_mps",
        "meas_vy_world_mps",
        "speed_error_mps",
        "roll_deg",
        "pitch_deg",
        "slip_rf",
        "slip_lf",
        "slip_lb",
        "slip_rb",
        "tau_rf_nm",
        "tau_lf_nm",
        "tau_lb_nm",
        "tau_rb_nm",
        "rotor_transition",
        "power_w",
        "force_saturated",
        "yaw_torque_saturated",
        "wheel_speed_saturated",
        "slope_enabled", "tilt_deg", "slope_gain", "gravity_forward_n", "gravity_left_n",
        "comp_forward_n", "comp_left_n", "comp_rf_nm", "comp_lf_nm", "comp_lb_nm", "comp_rb_nm",
        "chassis_x_m", "chassis_y_m", "model_mass_kg", "model_wheel_radius_m",
    )

    def __init__(self, every_n: int = 5, motion_param=None):
        from chassis_motion import ChassisMotionParam
        self.motion_param = motion_param or ChassisMotionParam()
        self.rows: list[tuple[float, ...]] = []
        self.every_n = max(1, int(every_n))
        self._counter = 0

    def append(self, tel: GimbalTelemetry) -> None:
        self._counter += 1
        if self._counter % self.every_n:
            return
        self.rows.append(
            (
                tel.sim_time_s,
                tel.cmd_vx_world_mps,
                tel.cmd_vy_world_mps,
                tel.chassis_vx_world_mps,
                tel.chassis_vy_world_mps,
                tel.chassis_speed_error_mps,
                math.degrees(tel.chassis_roll_rad),
                math.degrees(tel.chassis_pitch_rad),
                *tel.wheel_slip_ratio,
                *tel.wheel_torque_nm,
                1.0 if tel.rotor_transitioning else 0.0,
                tel.power_w,
                1 if tel.force_saturated else 0,
                1 if tel.torque_saturated else 0,
                1 if tel.wheel_speed_saturated else 0,
                int(tel.slope.enabled), math.degrees(tel.slope.tilt_rad), tel.slope.gain,
                *tel.slope.gravity_body_n, *tel.slope.force_body_n, *tel.slope.wheel_torque_nm,
                tel.chassis_x_m, tel.chassis_y_m, self.motion_param.mass_kg,
                self.motion_param.wheel_radius_m,
            )
        )

    def summary(self) -> str:
        if not self.rows:
            return "  movement CSV: no samples"
        n = len(self.rows)
        errs = [row[5] for row in self.rows]
        rms = math.sqrt(sum(e * e for e in errs) / n)
        peak = max(errs)
        slips = [abs(v) for row in self.rows for v in row[8:12]]
        mean_slip = sum(slips) / max(1, len(slips))
        max_roll = max(abs(row[6]) for row in self.rows)
        max_pitch = max(abs(row[7]) for row in self.rows)
        mean_power = sum(row[17] for row in self.rows) / n
        fsat = 100.0 * sum(row[18] for row in self.rows) / n
        tsat = 100.0 * sum(row[19] for row in self.rows) / n
        wsat = 100.0 * sum(row[20] for row in self.rows) / n
        return (
            f"  movement samples: {n}\n"
            f"  speed error: RMS {rms:.3f} m/s, peak {peak:.3f} m/s\n"
            f"  wheel slip: mean |slip| {mean_slip:.3f}\n"
            f"  body tilt: max |roll| {max_roll:.2f} deg, max |pitch| {max_pitch:.2f} deg\n"
            f"  mean mechanical power: {mean_power:.1f} W\n"
            f"  saturation: force {fsat:.1f}%, yaw-torque {tsat:.1f}%, "
            f"wheel-speed {wsat:.1f}% of samples"
        )

    def write_csv(self, path: Path) -> None:
        import csv

        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(self.COLUMNS)
            writer.writerows(self.rows)

IDENTITY_MAT = np.eye(3, dtype=np.float64).ravel()
ZERO_POS = np.zeros(3, dtype=np.float64)


def _add_sphere(scn, pos: np.ndarray, radius: float, rgba: tuple[float, float, float, float]) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([radius, 0.0, 0.0], dtype=np.float64),
        np.asarray(pos, dtype=np.float64),
        IDENTITY_MAT,
        np.asarray(rgba, dtype=np.float32),
    )
    scn.ngeom += 1


def _add_connector(
    scn,
    geom_type: int,
    width: float,
    p1: np.ndarray,
    p2: np.ndarray,
    rgba: tuple[float, float, float, float],
) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    if float(np.linalg.norm(p2 - p1)) < 1e-6:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        geom_type,
        np.zeros(3, dtype=np.float64),
        ZERO_POS,
        IDENTITY_MAT,
        np.asarray(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(
        g,
        geom_type,
        float(width),
        np.asarray(p1, dtype=np.float64),
        np.asarray(p2, dtype=np.float64),
    )
    scn.ngeom += 1


def draw_3d_overlays(
    scn,
    model,
    data,
    tel: GimbalTelemetry,
    cfg: GimbalSimConfig,
    trail: deque[tuple[np.ndarray, bool]],
    show_trail: bool = True,
    ray_length: float = 0.70,
) -> None:
    """Populate custom 3D visualization geoms into an MjvScene (viewer.user_scn or Renderer.scene)."""
    # Slope force arrows share one length scale, 0.02 m/N. Wheel arrows
    # show requested compensation ground force, before total motor limits.
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis_turntable")
    rotation = data.xmat[bid].reshape(3, 3)
    center = data.xpos[bid].copy() + rotation @ np.array([0., 0., .32])
    def force_arrow(origin, vector, color, width=.009):
        if np.linalg.norm(vector) > 1.e-6:
            _add_connector(scn, mujoco.mjtGeom.mjGEOM_ARROW, width,
                           origin, origin + .02 * vector, color)
    force_arrow(center, rotation @ np.array([*tel.slope.gravity_body_n, 0.]),
                (.98, .30, .24, 1.))
    force_arrow(center + rotation[:, 2]*.055,
                rotation @ np.array([*tel.slope.force_body_n, 0.]),
                (.18, .85, 1., 1.))
    _add_connector(scn, mujoco.mjtGeom.mjGEOM_ARROW, .009, center,
                   center + .45*rotation[:, 0], (.3, 1., .4, 1.))
    from chassis_motion import WHEEL_BODY_NAMES
    tangents = ((1, 1), (-1, 1), (-1, -1), (1, -1))
    for i, name in enumerate(WHEEL_BODY_NAMES):
        wheel_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        start = data.xpos[wheel_id].copy() + rotation[:, 2]*.09
        tangent = rotation @ np.array([*tangents[i], 0.]) / math.sqrt(2.)
        force_arrow(start, tangent * tel.slope.wheel_force_n[i], (1., .75, .18, 1.), .007)

    # 1. World compass ring on floor (r = 0.54 m, z = 0.004 m)
    ring_r = 0.54
    ring_z = 0.004
    n_ring = 36
    ring_rgba = (0.42, 0.50, 0.58, 0.55)
    for i in range(n_ring):
        a0 = 2.0 * math.pi * i / n_ring
        a1 = 2.0 * math.pi * (i + 1) / n_ring
        p0 = np.array([ring_r * math.cos(a0), ring_r * math.sin(a0), ring_z])
        p1 = np.array([ring_r * math.cos(a1), ring_r * math.sin(a1), ring_z])
        _add_connector(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0025, p0, p1, ring_rgba)

    # Cardinal tick marks (every 45 deg)
    for k in range(8):
        ang = k * math.pi / 4.0
        r_in = ring_r - (0.045 if k % 2 == 0 else 0.022)
        p0 = np.array([r_in * math.cos(ang), r_in * math.sin(ang), ring_z])
        p1 = np.array([ring_r * math.cos(ang), ring_r * math.sin(ang), ring_z])
        col = (0.90, 0.35, 0.35, 0.85) if k == 0 else (0.55, 0.64, 0.72, 0.65)
        _add_connector(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.003, p0, p1, col)

    # 2. Big Yaw world heading arrow (cyan) + ±A mechanical sweep corridor anchored
    #    at the actual 57.82 mm offset Small-Yaw pivot (yaw_link1)!
    big_yaw = tel.big_world_yaw_rad
    hub_z = 0.165
    hub_z += float(data.xpos[bid, 2]) - .037
    hub_center = np.array([tel.chassis_x_m, tel.chassis_y_m, hub_z])
    big_dir = np.array([math.cos(big_yaw), math.sin(big_yaw), 0.0])
    _add_connector(
        scn,
        mujoco.mjtGeom.mjGEOM_ARROW,
        0.009,
        hub_center + 0.16 * big_dir,
        hub_center + 0.68 * big_dir,
        (0.18, 0.85, 0.96, 0.92),
    )

    bid_syaw = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "yaw_link1")
    syaw_pivot = data.xpos[bid_syaw].copy()
    syaw_pivot[2] = hub_z

    # ±A mechanical sweep corridor attached to Big Yaw, centered on the true Small Yaw axis
    amp = cfg.patrol.small_yaw_amplitude_rad
    sector_r = 0.56
    for side in (-1.0, 1.0):
        ang = big_yaw + side * amp
        d_vec = np.array([math.cos(ang), math.sin(ang), 0.0])
        _add_connector(
            scn,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            0.0035,
            syaw_pivot + 0.06 * d_vec,
            syaw_pivot + sector_r * d_vec,
            (0.95, 0.62, 0.20, 0.76),
        )

    n_arc = 14
    for i in range(n_arc):
        a0 = big_yaw - amp + 2.0 * amp * i / n_arc
        a1 = big_yaw - amp + 2.0 * amp * (i + 1) / n_arc
        p0 = syaw_pivot + np.array([sector_r * math.cos(a0), sector_r * math.sin(a0), 0.0])
        p1 = syaw_pivot + np.array([sector_r * math.cos(a1), sector_r * math.sin(a1), 0.0])
        _add_connector(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.004, p0, p1, (0.98, 0.68, 0.22, 0.82))

    # 3. Actual boresight laser beam (from muzzle_tip along small_pitch +X)
    sid_muzzle = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "muzzle_tip")
    sid_origin = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "boresight_origin")
    muzzle_pos = data.site_xpos[sid_muzzle].copy()
    origin_pos = data.site_xpos[sid_origin].copy()
    bore_dir = data.site_xmat[sid_muzzle].reshape(3, 3)[:, 0]
    beam_end = muzzle_pos + ray_length * bore_dir

    # Color-coded by patrol world-sweep phase: emerald-cyan (+Vs) vs warm orange-red (-Vs)
    if tel.ref.forward_phase:
        beam_rgba = (0.20, 0.96, 0.68, 0.92)
    else:
        beam_rgba = (1.00, 0.42, 0.22, 0.92)
    _add_connector(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0045, muzzle_pos, beam_end, beam_rgba)
    _add_sphere(scn, beam_end, 0.014, beam_rgba)

    # 4. Target ideal boresight ghost ray (white translucent)
    ty = tel.ref.small_world_yaw_rad
    tp = tel.pitch_target_limited_rad
    tgt_dir = np.array(
        [math.cos(tp) * math.cos(ty), math.cos(tp) * math.sin(ty), math.sin(tp)],
        dtype=np.float64,
    )
    tgt_end = origin_pos + (ray_length + 0.178) * tgt_dir
    _add_connector(
        scn,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        0.0022,
        origin_pos + 0.18 * tgt_dir,
        tgt_end,
        (0.95, 0.97, 1.0, 0.55),
    )
    _add_sphere(scn, tgt_end, 0.011, (0.95, 0.97, 1.0, 0.72))

    # 5. 3D Swept Boresight Trajectory Trail
    if show_trail and len(trail) >= 2:
        pts = list(trail)
        n_pts = len(pts)
        for i in range(1, n_pts):
            p0, fwd0 = pts[i - 1]
            p1, fwd1 = pts[i]
            # Age factor in [0.08, 0.90]
            alpha = 0.08 + 0.82 * (i / n_pts) ** 1.6
            if fwd1:
                col = (0.18, 0.92, 0.68, alpha)
            else:
                col = (1.00, 0.46, 0.24, alpha)
            _add_connector(scn, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0030, p0, p1, col)


class TelemetryPlotter:
    """Maintains rolling telemetry buffers and builds MuJoCo MjvFigure overlays."""

    def __init__(self, window_s: float = 6.0, max_pts: int = 240):
        self.window_s = window_s
        self.max_pts = max_pts
        self.times: deque[float] = deque(maxlen=max_pts)
        self.sm_world_rate: deque[float] = deque(maxlen=max_pts)
        self.sm_world_rate_ref: deque[float] = deque(maxlen=max_pts)
        self.big_world_rate: deque[float] = deque(maxlen=max_pts)
        self.sm_rel: deque[float] = deque(maxlen=max_pts)
        self.sm_rel_ref: deque[float] = deque(maxlen=max_pts)
        self.pitch: deque[float] = deque(maxlen=max_pts)
        self.pitch_ref: deque[float] = deque(maxlen=max_pts)
        self.chassis_rate: deque[float] = deque(maxlen=max_pts)
        self.chassis_rate_cmd: deque[float] = deque(maxlen=max_pts)
        self.move_vx_cmd: deque[float] = deque(maxlen=max_pts)
        self.move_vx: deque[float] = deque(maxlen=max_pts)
        self.move_vy_cmd: deque[float] = deque(maxlen=max_pts)
        self.move_vy: deque[float] = deque(maxlen=max_pts)
        self.roll: deque[float] = deque(maxlen=max_pts)
        self.pitch_body: deque[float] = deque(maxlen=max_pts)
        self.slip: list[deque[float]] = [deque(maxlen=max_pts) for _ in range(4)]
        self.rotor_trans: deque[float] = deque(maxlen=max_pts)
        self.big_error: deque[float] = deque(maxlen=max_pts)
        self.small_error: deque[float] = deque(maxlen=max_pts)
        self.pitch_error: deque[float] = deque(maxlen=max_pts)

        self.fig_rates = self._make_figure(
            title="World Yaw Rates (deg/s)",
            xlabel="t (s)",
            ylim=(-240.0, 240.0),
            series=[
                ("Small Actual", (0.20, 0.95, 0.68)),
                ("Small Ref +-Vs", (0.95, 0.97, 1.00)),
                ("Big Yaw Vb", (0.20, 0.80, 0.98)),
            ],
        )
        self.fig_angles = self._make_figure(
            title="Small Yaw Rel & World Pitch (deg)",
            xlabel="t (s)",
            ylim=(-45.0, 45.0),
            series=[
                ("Small Rel", (1.00, 0.58, 0.22)),
                ("Rel Ref +-35", (0.95, 0.82, 0.55)),
                ("World Pitch", (0.96, 0.82, 0.24)),
                ("Pitch Ref +-20", (0.72, 0.78, 0.84)),
            ],
        )
        self.fig_chassis = self._make_figure(
            title="Chassis Spin (deg/s)",
            xlabel="t (s)",
            ylim=(-700.0, 700.0),
            series=[
                ("Chassis Actual", (0.35, 0.90, 0.62)),
                ("Chassis Cmd", (0.95, 0.97, 1.00)),
                ("Rotor Transition", (0.95, 0.55, 0.20)),
            ],
        )
        self.fig_move = self._make_figure(
            title="Move Velocity (m/s)",
            xlabel="t (s)",
            ylim=(-3.6, 3.6),
            series=[
                ("Vx Cmd", (0.95, 0.97, 1.00)),
                ("Vx Meas", (0.20, 0.95, 0.68)),
                ("Vy Cmd", (0.62, 0.68, 0.76)),
                ("Vy Meas", (1.00, 0.58, 0.22)),
            ],
        )
        self.fig_tilt = self._make_figure(
            title="Body Tilt & Wheel Slip",
            xlabel="t (s)",
            ylim=(-1.5, 1.5),
            series=[
                ("Roll (deg)", (0.95, 0.55, 0.20)),
                ("Pitch (deg)", (0.20, 0.80, 0.98)),
                ("Slip RF", (0.90, 0.90, 0.90)),
                ("Slip LF", (0.90, 0.70, 0.40)),
                ("Slip LB", (0.55, 0.90, 0.55)),
                ("Slip RB", (0.55, 0.75, 1.00)),
            ],
        )

        self.fig_errors = self._make_figure(
            title="Gimbal Tracking Error (deg)", xlabel="t (s)", ylim=(-5.0, 5.0),
            series=[("Big Yaw", (0.20, 0.80, 0.98)),
                    ("Small Yaw", (0.20, 0.95, 0.68)),
                    ("Pitch", (1.00, 0.58, 0.22))],
        )

    @staticmethod
    def _make_figure(
        title: str,
        xlabel: str,
        ylim: tuple[float, float],
        series: list[tuple[str, tuple[float, float, float]]],
    ) -> mujoco.MjvFigure:
        fig = mujoco.MjvFigure()
        mujoco.mjv_defaultFigure(fig)
        fig.title = title
        fig.xlabel = xlabel
        fig.flg_legend = 1
        fig.flg_extend = 0
        fig.flg_symmetric = 0
        fig.gridsize[0] = 4
        fig.gridsize[1] = 3
        fig.xformat = "%.1f"
        fig.yformat = "%.2g"
        fig.figurergba[:] = [0.05, 0.07, 0.10, 0.78]
        fig.panergba[:] = [0.09, 0.12, 0.16, 0.84]
        fig.range[1][0] = ylim[0]
        fig.range[1][1] = ylim[1]
        for idx, (label, rgb) in enumerate(series, start=16):
            fig.linename[idx] = label.encode("ascii")
            fig.linergb[idx] = rgb
        return fig

    def clear(self) -> None:
        self.times.clear()
        self.sm_world_rate.clear()
        self.sm_world_rate_ref.clear()
        self.big_world_rate.clear()
        self.sm_rel.clear()
        self.sm_rel_ref.clear()
        self.pitch.clear()
        self.pitch_ref.clear()
        self.chassis_rate.clear()
        self.chassis_rate_cmd.clear()
        self.move_vx_cmd.clear()
        self.move_vx.clear()
        self.move_vy_cmd.clear()
        self.move_vy.clear()
        self.roll.clear()
        self.pitch_body.clear()
        for buf in self.slip:
            buf.clear()
        self.rotor_trans.clear()
        self.big_error.clear()
        self.small_error.clear()
        self.pitch_error.clear()

    def append(self, tel: GimbalTelemetry, chassis_spin_cmd_rad_s: float) -> None:
        self.times.append(tel.sim_time_s)
        self.sm_world_rate.append(math.degrees(tel.small_world_yaw_rate_rad_s))
        self.sm_world_rate_ref.append(math.degrees(tel.ref.small_world_yaw_rate_rad_s))
        self.big_world_rate.append(math.degrees(tel.big_world_yaw_rate_rad_s))
        self.sm_rel.append(math.degrees(tel.small_rel_yaw_rad))
        self.sm_rel_ref.append(math.degrees(tel.ref.small_rel_yaw_rad))
        self.pitch.append(math.degrees(tel.world_pitch_rad))
        self.pitch_ref.append(math.degrees(tel.pitch_target_limited_rad))
        self.chassis_rate.append(math.degrees(tel.chassis_omega_rad_s))
        self.chassis_rate_cmd.append(math.degrees(chassis_spin_cmd_rad_s))
        self.move_vx_cmd.append(tel.cmd_vx_world_mps)
        self.move_vx.append(tel.chassis_vx_world_mps)
        self.move_vy_cmd.append(tel.cmd_vy_world_mps)
        self.move_vy.append(tel.chassis_vy_world_mps)
        self.roll.append(math.degrees(tel.chassis_roll_rad))
        self.pitch_body.append(math.degrees(tel.chassis_pitch_rad))
        for i, buf in enumerate(self.slip):
            buf.append(max(-1.5, min(1.5, tel.wheel_slip_ratio[i])))
        self.rotor_trans.append(600.0 if tel.rotor_transitioning else 0.0)
        self.big_error.append(math.degrees(tel.err_big_yaw_rad))
        self.small_error.append(math.degrees(tel.err_small_world_yaw_rad))
        self.pitch_error.append(math.degrees(tel.err_pitch_rad))

    @staticmethod
    def _fill_line(fig: mujoco.MjvFigure, idx: int, xs: np.ndarray, ys: np.ndarray) -> None:
        idx += 16  # first slots hold compact transition markers
        n = min(len(xs), 1000)
        fig.linepnt[idx] = n
        if n > 0:
            fig.linedata[idx, 0 : 2 * n : 2] = xs[:n]
            fig.linedata[idx, 1 : 2 * n : 2] = ys[:n]

    def build_overlays(self, viewport_w: int, viewport_h: int):
        if len(self.times) < 2:
            return []
        xs = np.fromiter(self.times, dtype=np.float32)
        t_end = float(xs[-1])
        t_start = max(0.0, t_end - self.window_s)
        t_hi = max(self.window_s, t_end)

        self.fig_rates.range[0][0] = t_start
        self.fig_rates.range[0][1] = t_hi
        self._fill_line(self.fig_rates, 0, xs, np.fromiter(self.sm_world_rate, dtype=np.float32))
        self._fill_line(self.fig_rates, 1, xs, np.fromiter(self.sm_world_rate_ref, dtype=np.float32))
        self._fill_line(self.fig_rates, 2, xs, np.fromiter(self.big_world_rate, dtype=np.float32))

        self.fig_angles.range[0][0] = t_start
        self.fig_angles.range[0][1] = t_hi
        self._fill_line(self.fig_angles, 0, xs, np.fromiter(self.sm_rel, dtype=np.float32))
        self._fill_line(self.fig_angles, 1, xs, np.fromiter(self.sm_rel_ref, dtype=np.float32))
        self._fill_line(self.fig_angles, 2, xs, np.fromiter(self.pitch, dtype=np.float32))
        self._fill_line(self.fig_angles, 3, xs, np.fromiter(self.pitch_ref, dtype=np.float32))

        self.fig_chassis.range[0][0] = t_start
        self.fig_chassis.range[0][1] = t_hi
        self._fill_line(self.fig_chassis, 0, xs, np.fromiter(self.chassis_rate, dtype=np.float32))
        self._fill_line(self.fig_chassis, 1, xs, np.fromiter(self.chassis_rate_cmd, dtype=np.float32))
        self._fill_line(self.fig_chassis, 2, xs, np.fromiter(self.rotor_trans, dtype=np.float32))

        self.fig_move.range[0][0] = t_start
        self.fig_move.range[0][1] = t_hi
        self._fill_line(self.fig_move, 0, xs, np.fromiter(self.move_vx_cmd, dtype=np.float32))
        self._fill_line(self.fig_move, 1, xs, np.fromiter(self.move_vx, dtype=np.float32))
        self._fill_line(self.fig_move, 2, xs, np.fromiter(self.move_vy_cmd, dtype=np.float32))
        self._fill_line(self.fig_move, 3, xs, np.fromiter(self.move_vy, dtype=np.float32))

        self.fig_tilt.range[0][0] = t_start
        self.fig_tilt.range[0][1] = t_hi
        self._fill_line(self.fig_tilt, 0, xs, np.fromiter(self.roll, dtype=np.float32))
        self._fill_line(self.fig_tilt, 1, xs, np.fromiter(self.pitch_body, dtype=np.float32))
        for i, buf in enumerate(self.slip):
            self._fill_line(self.fig_tilt, 2 + i, xs, np.fromiter(buf, dtype=np.float32))

        self._fill_line(self.fig_errors, 0, xs, np.fromiter(self.big_error, dtype=np.float32))
        self._fill_line(self.fig_errors, 1, xs, np.fromiter(self.small_error, dtype=np.float32))
        self._fill_line(self.fig_errors, 2, xs, np.fromiter(self.pitch_error, dtype=np.float32))
        error_peak = max(1.0, *(abs(v) for buf in (self.big_error, self.small_error, self.pitch_error) for v in buf))
        self.fig_errors.range[1] = [-error_peak * 1.2, error_peak * 1.2]

        figures = [self.fig_rates, self.fig_angles, self.fig_chassis,
                   self.fig_move, self.fig_tilt, self.fig_errors]
        # Six readable plots in two columns. The old five-row layout left only
        # a few pixels for the waveform after title, legend and axis labels.
        margin = 8
        panel_w = max(1, int(viewport_w * 0.62))
        fig_w = max(1, (panel_w - 3 * margin) // 2)
        fig_h = max(1, (viewport_h - 4 * margin - 28) // 3)
        left = viewport_w - panel_w
        transitions = np.fromiter(self.rotor_trans, dtype=np.float32) > 0
        result = []
        for i, fig in enumerate(figures):
            fig.range[0] = [t_start, t_hi]
            self._shade_transitions(fig, xs, transitions)
            rect = mujoco.MjrRect(left + margin + (i % 2) * (fig_w + margin),
                                 viewport_h - margin - (i // 2 + 1) * fig_h - (i // 2) * margin,
                                 fig_w, fig_h)
            result.append((rect, fig))
        return result

    @staticmethod
    def _shade_transitions(fig, xs, transitions):
        # Reserve only the bottom 2.5% of the range for transition markers.
        # Full-height fill hides the signal because MuJoCo draws these strips
        # over other lines. Separate strips keep cruise intervals unmarked.
        for slot in range(16):
            fig.linepnt[slot] = 0
        active = np.flatnonzero(transitions)
        groups = np.split(active, np.flatnonzero(np.diff(active) > 1) + 1)
        for slot, group in enumerate(groups[:16]):
            if not len(group):
                continue
            x_values = np.repeat(xs[group], 2)
            low, high = fig.range[1]
            y_values = np.tile([low, low + .025 * (high - low)], len(group))
            n = min(len(x_values), 1000)
            fig.linepnt[slot] = n
            fig.linedata[slot, :2*n:2] = x_values[:n]
            fig.linedata[slot, 1:2*n:2] = y_values[:n]
            fig.linergb[slot] = [0.42, 0.48, 0.56]



def build_hud_texts(
    tel: GimbalTelemetry,
    cfg: GimbalSimConfig,
    dynamics_mode: bool,
    paused: bool,
    speed: float,
    chassis_spin: float,
    cam_mode_name: str,
    variable_rotor: bool = False,
    sprint: bool = False,
    freeze_patrol: bool = False,
    move_profile: str = "none",
    requested_velocity: tuple[float, float] = (0.0, 0.0),
) -> list[tuple[int, int, str, str]]:
    state_tag = "PAUSED" if paused else f"RUNNING {speed:.2f}x"

    left_col = "\n".join([
        "Sentry Patrol", "State", "Mode", "Rotor", "Move request", "Move command", "Move measured",
        "Speed error", "Roll / Pitch", "Track error", "Power", "Plot bands",
        "Slope comp [B]", "Tilt / gain", "Comp fwd / left", "Wheel comp Nm", "RF / LF", "LB / RB",
        "Arrows: red / cyan", "Gold / green", "CAD mass / radius", "Ramp (+X)",
    ])
    right_col = "\n".join([
        f"t={tel.sim_time_s:.2f}s",
        f"{state_tag}",
        "Dynamics" if dynamics_mode else "Kinematic",
        f"{chassis_spin:+.2f} rad/s ({'transition' if tel.rotor_transitioning else 'cruise'})",
        f"{requested_velocity[0]:+.2f}, {requested_velocity[1]:+.2f} m/s",
        f"{tel.cmd_vx_world_mps:+.2f}, {tel.cmd_vy_world_mps:+.2f} m/s",
        f"{tel.chassis_vx_world_mps:+.2f}, {tel.chassis_vy_world_mps:+.2f} m/s",
        f"{tel.chassis_speed_error_mps:.3f} m/s",
        f"{math.degrees(tel.chassis_roll_rad):+.2f}, {math.degrees(tel.chassis_pitch_rad):+.2f} deg",
        f"{math.degrees(tel.err_big_yaw_rad):+.2f}/{math.degrees(tel.err_small_world_yaw_rad):+.2f}/{math.degrees(tel.err_pitch_rad):+.2f} deg",
        f"{tel.power_w:.1f} W",
        "Marks = rotor transition",
        ('ON' if tel.slope.enabled else 'OFF') if dynamics_mode else 'Inactive (kinematic)',
        f"{math.degrees(tel.slope.tilt_rad):.2f} deg / {tel.slope.gain:.3f}",
        f"{tel.slope.force_body_n[0]:+.2f} / {tel.slope.force_body_n[1]:+.2f} N",
        "Requested, before total limits",
        ' / '.join(f'{v:+.2f}' for v in tel.slope.wheel_torque_nm[:2]),
        ' / '.join(f'{v:+.2f}' for v in tel.slope.wheel_torque_nm[2:]),
        "Gravity / compensation",
        "Wheel comp / chassis forward",
        f"{cfg.chassis_motion.mass_kg:.2f} kg / {cfg.chassis_motion.wheel_radius_m:.5f} m",
        "x=1.5..8.5 m; 3 deg -> 12 deg -> top",
    ])

    keys_left = "Hotkeys"
    keys_right = (
        "[WASD] Hold to move  [Q] Sprint  [P] Pause  [R] Reset  [G] Plots  [V] Camera\n"
        "[B] Slope comp  [O/X] Rotor  [M] Mode  [F] Patrol  [C] Coupling  [L] Limit  [T] Trail  [,/.] Speed"
    )
    return [
        (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_TOPLEFT, left_col, right_col),
        (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, keys_left, keys_right),
    ]


def apply_camera_preset(
    cam,
    cam_idx: int,
    big_world_yaw_rad: float,
    chassis_xy: tuple[float, float] = (0.0, 0.0),
) -> None:
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cx, cy = float(chassis_xy[0]), float(chassis_xy[1])
    if cam_idx == 0:  # Iso 3/4
        cam.lookat[:] = [cx + 0.02, cy + 0.0, 0.24]
        cam.distance = 2.15
        cam.azimuth = 132.0
        cam.elevation = -27.0
    elif cam_idx == 1:  # Top-Down Yaw
        cam.lookat[:] = [cx + 0.0, cy + 0.0, 0.20]
        cam.distance = 2.65
        cam.azimuth = 90.0
        cam.elevation = -89.0
    elif cam_idx == 2:  # Side Pitch
        cam.lookat[:] = [cx + 0.08, cy + 0.0, 0.26]
        cam.distance = 1.45
        cam.azimuth = 90.0
        cam.elevation = -8.0
    elif cam_idx == 3:  # Follow Big-Yaw Frame (rotates with Big Yaw so Small Yaw sweep is centered!)
        cam.lookat[:] = [cx + 0.05, cy + 0.0, 0.26]
        cam.distance = 1.90
        cam.azimuth = math.degrees(big_world_yaw_rad) - 145.0
        cam.elevation = -28.0


def run_offscreen_render(
    model,
    cfg: GimbalSimConfig,
    chassis_spin: float,
    dynamics_mode: bool,
    duration_s: float,
    snapshot_dir: Optional[Path] = None,
    video_path: Optional[Path] = None,
    camera_name: str = "iso",
    fps: int = 30,
    width: int = 1280,
    height: int = 720,
    rotor_param: Optional[ChassisRotorParam] = None,
    variable_rotor: bool = False,
    rotor_seed: int = 1,
    move_profile: str = "none",
    move_duration_s: float = 8.0,
    follow_cam: bool = True,
    csv_path: Optional[Path] = None,
) -> None:
    """Render verification snapshots and/or MP4 video offscreen via mujoco.Renderer."""
    data = mujoco.MjData(model)
    ctrl = SentryPatrolController(model, cfg)
    tel = ctrl.reset(data)

    rotor = VariableRotorProfile()
    if variable_rotor and rotor_param is not None:
        rotor.reset(
            measured_wz_rad_s=chassis_spin,
            seed=rotor_seed,
            raw_config=rotor_param.variable_rotor,
            max_yaw_rate=rotor_param.max_yaw_rate_rad_s,
        )

    profile = (
        MoveProfile(move_profile, cfg.chassis_motion.base_speed_mps, move_duration_s)
        if move_profile != "none"
        else None
    )
    recorder = MovementRecorder(every_n=5, motion_param=cfg.chassis_motion)

    control_dt = 0.001
    steps_per_frame = max(1, int(round(1.0 / (fps * control_dt))))
    n_frames = int(round(duration_s * fps))

    sid_muzzle = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "muzzle_tip")
    trail: deque[tuple[np.ndarray, bool]] = deque(maxlen=200)

    if snapshot_dir is not None:
        snapshot_dir.mkdir(parents=True, exist_ok=True)
    ffmpeg_proc = None
    if video_path is not None:
        video_path.parent.mkdir(parents=True, exist_ok=True)
        ffmpeg_proc = subprocess.Popen(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "rgb24",
                "-s",
                f"{width}x{height}",
                "-r",
                str(fps),
                "-i",
                "-",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "20",
                str(video_path),
            ],
            stdin=subprocess.PIPE,
        )

    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam_map = {"iso": 0, "top": 1, "side": 2, "big_yaw": 3}
    cam_idx = cam_map.get(camera_name, 0)

    snap_indices = {int(n_frames * f) for f in (0.25, 0.55, 0.85)} if snapshot_dir else set()

    with mujoco.Renderer(model, height=height, width=width) as renderer:
        for frame in range(n_frames):
            for _ in range(steps_per_frame):
                if variable_rotor and rotor_param is not None:
                    spin_cmd = rotor.step(
                        control_dt,
                        rotor_param.variable_rotor,
                        rotor_param.max_yaw_rate_rad_s,
                    )
                else:
                    spin_cmd = chassis_spin
                if profile is not None:
                    target_vx, target_vy = profile.target(tel.sim_time_s)
                else:
                    target_vx = target_vy = 0.0
                if variable_rotor and rotor_param is not None:
                    ctrl.set_rotor_transition(rotor.transitioning, rotor.transition_progress)
                else:
                    ctrl.set_rotor_transition(False, 0.0)
                if dynamics_mode:
                    tel = ctrl.step_dynamics(
                        data,
                        control_dt,
                        chassis_spin_rad_s=spin_cmd,
                        cmd_vx_world_mps=target_vx,
                        cmd_vy_world_mps=target_vy,
                    )
                    ctrl.contact.advance(data, control_dt)
                else:
                    tel = ctrl.step_kinematic(
                        data,
                        control_dt,
                        chassis_spin_rad_s=spin_cmd,
                        cmd_vx_world_mps=target_vx,
                        cmd_vy_world_mps=target_vy,
                    )
                recorder.append(tel)

            muzzle = data.site_xpos[sid_muzzle].copy()
            bore_dir = data.site_xmat[sid_muzzle].reshape(3, 3)[:, 0]
            trail.append((muzzle + 0.70 * bore_dir, tel.ref.forward_phase))

            apply_camera_preset(
                cam,
                cam_idx,
                tel.big_world_yaw_rad,
                (tel.chassis_x_m, tel.chassis_y_m) if follow_cam else (0.0, 0.0),
            )
            if follow_cam:
                cam.lookat[2] += float(data.xpos[ctrl.bid_chassis, 2]) - .037
            renderer.update_scene(data, camera=cam)
            draw_3d_overlays(renderer.scene, model, data, tel, cfg, trail, show_trail=True)
            rgb = renderer.render()

            if ffmpeg_proc is not None and ffmpeg_proc.stdin is not None:
                ffmpeg_proc.stdin.write(rgb.tobytes())

            if frame in snap_indices and snapshot_dir is not None:
                out_png = snapshot_dir / f"patrol_{camera_name}_t{tel.sim_time_s:.2f}s.png"
                p = subprocess.Popen(
                    [
                        "ffmpeg",
                        "-y",
                        "-loglevel",
                        "error",
                        "-f",
                        "rawvideo",
                        "-pix_fmt",
                        "rgb24",
                        "-s",
                        f"{width}x{height}",
                        "-i",
                        "-",
                        str(out_png),
                    ],
                    stdin=subprocess.PIPE,
                )
                p.communicate(rgb.tobytes())
                print(f"Saved snapshot: {out_png}")

    if ffmpeg_proc is not None:
        if ffmpeg_proc.stdin is not None:
            ffmpeg_proc.stdin.close()
        ffmpeg_proc.wait()
        print(f"Saved video: {video_path}")

    if csv_path is not None:
        recorder.write_csv(csv_path)
        print(f"Saved movement CSV: {csv_path}")
    print(recorder.summary())


def run_interactive(
    model,
    cfg: GimbalSimConfig,
    initial_chassis_spin: float,
    dynamics_mode: bool,
    rotor_param: Optional[ChassisRotorParam] = None,
    initial_variable_rotor: bool = False,
    rotor_seed: int = 1,
    move_profile: str = "none",
    move_duration_s: float = 8.0,
    follow_cam: bool = True,
    csv_path: Optional[Path] = None,
) -> None:
    """Launch the interactive MuJoCo viewer with collapsible telemetry docks."""
    data = mujoco.MjData(model)
    ctrl = SentryPatrolController(model, cfg)
    tel = ctrl.reset(data)

    rotor = VariableRotorProfile()
    variable_rotor = initial_variable_rotor and rotor_param is not None
    if variable_rotor:
        rotor.reset(
            measured_wz_rad_s=initial_chassis_spin,
            seed=rotor_seed,
            raw_config=rotor_param.variable_rotor,
            max_yaw_rate=rotor_param.max_yaw_rate_rad_s,
        )

    profile = (
        MoveProfile(move_profile, cfg.chassis_motion.base_speed_mps, move_duration_s)
        if move_profile != "none"
        else None
    )
    recorder = MovementRecorder(every_n=5, motion_param=cfg.chassis_motion)

    state = {
        "paused": False,
        "reset_req": False,
        "dynamics": dynamics_mode,
        "spin_idx": 0,
        "fixed_spin": initial_chassis_spin,
        "chassis_spin": initial_chassis_spin,
        "variable_rotor": variable_rotor,
        "speed_idx": PLAYBACK_SPEEDS.index(1.0),
        "show_trail": True,
        "show_plots": False,
        "show_status": False,
        "cam_idx": 0,
        "cam_apply_once": True,
        "sprint": False,
        "freeze_patrol": False,
    }
    if initial_chassis_spin in CHASSIS_SPIN_PRESETS:
        state["spin_idx"] = CHASSIS_SPIN_PRESETS.index(initial_chassis_spin)

    def on_key(keycode: int) -> None:
        if keycode in (ord("P"), ord(" ")):
            state["paused"] = not state["paused"]
        elif keycode == ord("R"):
            state["reset_req"] = True
        elif keycode == ord("O"):
            state["spin_idx"] = (state["spin_idx"] + 1) % len(CHASSIS_SPIN_PRESETS)
            state["fixed_spin"] = CHASSIS_SPIN_PRESETS[state["spin_idx"]]
            if not state["variable_rotor"]:
                state["chassis_spin"] = state["fixed_spin"]
        elif keycode == ord("X"):
            if rotor_param is not None:
                state["variable_rotor"] = not state["variable_rotor"]
                if state["variable_rotor"]:
                    rotor.reset(
                        measured_wz_rad_s=state["chassis_spin"],
                        seed=rotor_seed,
                        raw_config=rotor_param.variable_rotor,
                        max_yaw_rate=rotor_param.max_yaw_rate_rad_s,
                    )
                else:
                    state["chassis_spin"] = state["fixed_spin"]
        elif keycode == ord("B"):
            ctrl.motion.slope_enabled = not ctrl.motion.slope_enabled
        elif keycode == ord("M"):
            state["dynamics"] = not state["dynamics"]
            state["reset_req"] = True
        elif keycode == ord("F"):
            state["freeze_patrol"] = not state["freeze_patrol"]
            ctrl.set_freeze_patrol(state["freeze_patrol"])
        elif keycode == ord("Q"):
            state["sprint"] = not state["sprint"]
        elif keycode == ord("C"):
            cfg.yaw_disturbance.enabled = not cfg.yaw_disturbance.enabled
        elif keycode == ord("L"):
            cfg.apply_firmware_pitch_limit = not cfg.apply_firmware_pitch_limit
        elif keycode == ord("T"):
            state["show_trail"] = not state["show_trail"]
        elif keycode == ord("H"):
            state["show_status"] = not state["show_status"]
        elif keycode == ord("G"):
            state["show_plots"] = not state["show_plots"]
        elif keycode == ord("V"):
            state["cam_idx"] = (state["cam_idx"] + 1) % len(CAMERA_MODES)
            state["cam_apply_once"] = True
        elif keycode == ord(","):
            state["speed_idx"] = max(0, state["speed_idx"] - 1)
        elif keycode == ord("."):
            state["speed_idx"] = min(len(PLAYBACK_SPEEDS) - 1, state["speed_idx"] + 1)

    control_dt = 0.001
    sid_muzzle = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "muzzle_tip")

    trail: deque[tuple[np.ndarray, bool]] = deque(maxlen=220)
    plotter = TelemetryPlotter(window_s=6.0, max_pts=240)

    print("Launching MuJoCo Sentry Gimbal Patrol Visualizer...")
    print(f"  Config source : {cfg.config_source}")
    print(
        f"  Patrol params : Tb={cfg.patrol.big_yaw_period_s}s (+{360.0/cfg.patrol.big_yaw_period_s:.1f} deg/s), "
        f"A=±{math.degrees(cfg.patrol.small_yaw_amplitude_rad):.1f} deg, T={cfg.patrol.small_yaw_period_s}s, "
        f"Pitch=±{math.degrees(cfg.patrol.pitch_amplitude_rad):.1f} deg "
        f"(Tp={cfg.patrol.pitch_period_s}s rounded-triangle, turn={cfg.patrol.pitch_turn_fraction:.2f})"
    )
    print(
        f"  Derived rates : Vs=±{math.degrees(tel.ref.patrol_sweep_rate_rad_s):.2f} deg/s, "
        f"T_fwd={tel.ref.forward_time_s:.3f}s, T_bwd={tel.ref.backward_time_s:.3f}s"
    )
    if rotor_param is not None:
        vrc = rotor_param.variable_rotor
        print(
            f"  Variable rotor: {vrc.omega_min_rad_s:.1f}..{vrc.omega_max_rad_s:.1f} rad/s, "
            f"step>={vrc.min_step_rad_s:.1f}, |alpha|<={vrc.max_accel_rad_s2:.1f} rad/s^2, "
            f"dwell {vrc.dwell_min_s:.2f}..{vrc.dwell_max_s:.2f}s, "
            f"dir={'+' if vrc.direction >= 0 else '-'} (max yaw {rotor_param.max_yaw_rate_rad_s:.2f} rad/s)"
        )
    print(
        "  Hotkeys       : [WASD] Move | [B] Slope Compensation | [Q] Sprint | [O] Chassis Spin | [M] Dyn/Ideal | "
        "[F] Freeze Patrol | [P] Pause | [R] Reset | [X] Variable Rotor | [C] Coupling FF | "
        "[L] PitchLimit | [T] Trail | [H] Status | [G] Plots | [V] Camera | [,/.] Speed"
    )
    print(
        f"  Move model    : CAD r={cfg.chassis_motion.wheel_radius_m:.5f} m, "
        f"d={cfg.chassis_motion.wheel_to_center_m:.5f} m, m={cfg.chassis_motion.mass_kg:.2f} kg; "
        f"vmax={cfg.chassis_motion.max_linear_speed_mps:.2f} m/s, "
        f"wzmax={cfg.chassis_motion.max_yaw_rate_rad_s:.1f} rad/s"
    )

    print("  Contact       : <=0.1 ms physics/contact updates; 1 kHz control; "
          + ("native arithmetic" if ctrl.contact._kernel is not None else "Python arithmetic"))
    with HeldMovementKeys() as movement_keys, launch_viewer(
        model,
        data,
        key_callback=on_key,
        show_left_ui=False,
        show_right_ui=False,
    ) as viewer:
        apply_camera_preset(viewer.cam, state["cam_idx"], tel.big_world_yaw_rad)
        state["cam_apply_once"] = False

        last_chassis_z = float(data.xpos[ctrl.bid_chassis, 2])
        last_chassis_xy = (tel.chassis_x_m, tel.chassis_y_m)
        last_big_yaw = tel.big_world_yaw_rad
        last_wall = time.perf_counter()
        sim_accum = 0.0
        trail_accum = 0.0
        plot_accum = 0.0
        render_interval = 1.0 / 60.0

        while viewer.is_running():
            now = time.perf_counter()
            wall_dt = min(now - last_wall, 0.05)
            last_wall = now

            # World-frame operator command: scripted profile overrides held keys.
            if profile is not None:
                target_vx, target_vy = profile.target(tel.sim_time_s)
            else:
                speed_cmd = (
                    cfg.chassis_motion.sprint_speed_mps
                    if state["sprint"]
                    else cfg.chassis_motion.base_speed_mps
                )
                target_vx, target_vy = movement_keys.poll(
                    speed_cmd, inhibit=state["paused"] or state["reset_req"]
                )

            with viewer.lock():
                if state["reset_req"]:
                    tel = ctrl.reset(data)
                    if state["variable_rotor"] and rotor_param is not None:
                        rotor.reset(
                            measured_wz_rad_s=state["chassis_spin"],
                            seed=rotor_seed,
                            raw_config=rotor_param.variable_rotor,
                            max_yaw_rate=rotor_param.max_yaw_rate_rad_s,
                        )
                    trail.clear()
                    plotter.clear()
                    sim_accum = 0.0
                    trail_accum = 0.0
                    plot_accum = 0.0
                    state["reset_req"] = False
                    state["cam_apply_once"] = True
                    target_vx = target_vy = 0.0
                    ctrl.set_freeze_patrol(state["freeze_patrol"])

                speed = PLAYBACK_SPEEDS[state["speed_idx"]]
                if not state["paused"]:
                    sim_accum += wall_dt * speed
                    max_steps = 40  # Keep GUI responsive even under slow frames
                    n_ctrl = min(int(sim_accum / control_dt), max_steps)
                    sim_accum -= n_ctrl * control_dt
                    for _ in range(n_ctrl):
                        if state["variable_rotor"] and rotor_param is not None:
                            spin_cmd = rotor.step(
                                control_dt,
                                rotor_param.variable_rotor,
                                rotor_param.max_yaw_rate_rad_s,
                            )
                            state["chassis_spin"] = spin_cmd
                        else:
                            spin_cmd = state["fixed_spin"]
                            state["chassis_spin"] = spin_cmd
                        if state["variable_rotor"] and rotor_param is not None:
                            ctrl.set_rotor_transition(
                                rotor.transitioning, rotor.transition_progress
                            )
                        else:
                            ctrl.set_rotor_transition(False, 0.0)
                        if state["dynamics"]:
                            tel = ctrl.step_dynamics(
                                data,
                                control_dt,
                                chassis_spin_rad_s=spin_cmd,
                                cmd_vx_world_mps=target_vx,
                                cmd_vy_world_mps=target_vy,
                            )
                            ctrl.contact.advance(data, control_dt)
                        else:
                            tel = ctrl.step_kinematic(
                                data,
                                control_dt,
                                chassis_spin_rad_s=spin_cmd,
                                cmd_vx_world_mps=target_vx,
                                cmd_vy_world_mps=target_vy,
                            )
                        recorder.append(tel)

                        trail_accum += control_dt
                        if trail_accum >= 0.02:
                            trail_accum = 0.0
                            muzzle = data.site_xpos[sid_muzzle].copy()
                            bore_dir = data.site_xmat[sid_muzzle].reshape(3, 3)[:, 0]
                            trail.append((muzzle + 0.70 * bore_dir, tel.ref.forward_phase))

                        plot_accum += control_dt
                        if plot_accum >= 0.025:
                            plot_accum = 0.0
                            plotter.append(tel, state["chassis_spin"])

                # Preserve mouse orbit/zoom, translating the camera as the chassis moves.
                if state["cam_apply_once"]:
                    apply_camera_preset(viewer.cam, state["cam_idx"], tel.big_world_yaw_rad,
                                        (tel.chassis_x_m, tel.chassis_y_m) if follow_cam else (0.0, 0.0))
                    if follow_cam:
                        viewer.cam.lookat[2] += float(data.xpos[ctrl.bid_chassis, 2]) - .037
                    state["cam_apply_once"] = False
                else:
                    if follow_cam:
                        viewer.cam.lookat[0] += tel.chassis_x_m-last_chassis_xy[0]
                        viewer.cam.lookat[1] += tel.chassis_y_m-last_chassis_xy[1]
                        viewer.cam.lookat[2] += float(data.xpos[ctrl.bid_chassis, 2])-last_chassis_z
                    if state["cam_idx"] == 3:
                        delta = tel.big_world_yaw_rad-last_big_yaw
                        viewer.cam.azimuth += math.degrees(math.atan2(math.sin(delta), math.cos(delta)))
                last_chassis_z = float(data.xpos[ctrl.bid_chassis, 2])
                last_chassis_xy = (tel.chassis_x_m, tel.chassis_y_m)
                last_big_yaw = tel.big_world_yaw_rad
                viewer.set_panel_visibility(status=state["show_status"], plots=state["show_plots"])
                viewer.update_scene()
                draw_3d_overlays(
                    viewer.user_scn,
                    model,
                    data,
                    tel,
                    cfg,
                    trail,
                    show_trail=state["show_trail"],
                )

            # Queue telemetry for the reserved docks, outside scene construction.
            viewer.set_texts(
                build_hud_texts(
                    tel=tel,
                    cfg=cfg,
                    dynamics_mode=state["dynamics"],
                    paused=state["paused"],
                    speed=speed,
                    chassis_spin=state["chassis_spin"],
                    cam_mode_name=CAMERA_MODES[state["cam_idx"]],
                    variable_rotor=state["variable_rotor"],
                    sprint=state["sprint"],
                    freeze_patrol=state["freeze_patrol"],
                    move_profile=move_profile,
                    requested_velocity=(target_vx, target_vy),
                )
            )
            if state["show_plots"]:
                vp = viewer.viewport
                if vp.width > 0 and vp.height > 0:
                    figs = plotter.build_overlays(vp.width, vp.height)
                    if figs:
                        viewer.set_figures(figs)
            else:
                viewer.clear_figures()

            viewer.sync()
            elapsed = time.perf_counter() - now
            if elapsed < render_interval:
                time.sleep(render_interval - elapsed)

    if csv_path is not None:
        recorder.write_csv(csv_path)
        print(f"Saved movement CSV: {csv_path}")
    print(recorder.summary())


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="MuJoCo 3D visualization of PLDX_Template_mc02 gimbal patrol mode on sentry_real."
    )
    parser.add_argument("--model-dir", type=Path, default=DEFAULT_MODEL_DIR, help="Path to sentry_real CAD model dir")
    parser.add_argument("--xml", type=Path, default=DEFAULT_OUTPUT, help="Generated MuJoCo MJCF path")
    parser.add_argument("--rebuild-xml", action="store_true", help="Force regenerate MJCF XML from URDF")
    parser.add_argument("--full-mesh", action="store_true", help="Use full 640k-triangle raw STLs")
    parser.add_argument("--sentry-yaml", type=Path, default=DEFAULT_SENTRY_YAML, help="Path to PLDX sentry.yaml")

    # Patrol parameter overrides (default: loaded from sentry.yaml)
    parser.add_argument("--big-yaw-period", type=float, default=None, help="Big Yaw full revolution period (s)")
    parser.add_argument("--small-yaw-amp-deg", type=float, default=None, help="Small Yaw mechanical amplitude (deg)")
    parser.add_argument("--small-yaw-period", type=float, default=None, help="Small Yaw full back-and-forth period (s)")
    parser.add_argument("--pitch-amp-deg", type=float, default=None, help="World Pitch rounded-triangle amplitude (deg)")
    parser.add_argument("--pitch-period", type=float, default=None, help="World Pitch period (s); keep coprime with small-yaw period")
    parser.add_argument(
        "--pitch-turn-fraction",
        type=float,
        default=None,
        help="Pitch turnaround share of each cycle, (0, 1]; 0.2 = 80%% cruise (sentry.yaml)",
    )

    # Runtime options
    parser.add_argument("--chassis-spin", type=float, default=0.0, help="Initial chassis 小陀螺 spin rate (rad/s)")
    parser.add_argument(
        "--variable-rotor",
        action="store_true",
        help="Start in ROTOR_VARIABLE variable-speed 小陀螺 mode (toggle with X)",
    )
    parser.add_argument("--rotor-seed", type=int, default=1, help="Deterministic xorshift32 seed for --variable-rotor")
    parser.add_argument("--mode", choices=["dynamics", "kinematic"], default="dynamics", help="Physics SMC+PID or ideal ref")
    parser.add_argument("--coupling-ff", action="store_true", help="Enable dual-yaw inertial coupling feedforward at startup")
    parser.add_argument("--pitch-limit", action="store_true", help="Enforce firmware -25/+35 deg mechanical PitchLimit at startup")

    # Chassis translation / movement-performance test (Q8-Q22)
    parser.add_argument(
        "--move-profile",
        choices=MOVE_PROFILE_CHOICES,
        default="none",
        help="Deterministic world-frame velocity profile for repeatable tests",
    )
    parser.add_argument("--move-duration", type=float, default=8.0, help="Scripted profile duration (s)")
    parser.add_argument("--move-speed", type=float, default=None, help="Base translation speed (m/s)")
    parser.add_argument("--sprint-speed", type=float, default=None, help="Q-key sprint speed (m/s)")
    parser.add_argument("--move-accel", type=float, default=None, help="Command ramp acceleration (m/s^2)")
    parser.add_argument("--move-decel", type=float, default=None, help="Command ramp deceleration (m/s^2)")
    parser.add_argument("--csv", type=Path, default=None, help="Write movement telemetry CSV to this path")
    parser.add_argument("--no-follow-cam", action="store_true", help="Keep camera at the world origin")
    parser.add_argument("--pid-wheel-p", type=float, default=None, help="Wheel speed loop P (firmware 1.0)")
    parser.add_argument("--pid-velocity-p", type=float, default=None, help="Chassis vx/vy loop P (firmware 14.0)")
    parser.add_argument("--pid-omega-p", type=float, default=None, help="Chassis yaw-rate loop P (firmware 30.0)")
    parser.add_argument("--mu-long", type=float, default=None, help="Longitudinal wheel friction coefficient")
    parser.add_argument("--mu-lat", type=float, default=None, help="Omni roller lateral friction coefficient")
    parser.add_argument("--contact-k", type=float, default=None, help="Wheel-ground normal stiffness (N/m)")
    parser.add_argument("--contact-c", type=float, default=None, help="Wheel-ground normal damping (N*s/m)")

    # Headless rendering options
    parser.add_argument("--snapshot-dir", type=Path, default=None, help="Render offscreen PNG snapshots to this dir and exit")
    parser.add_argument("--render-video", type=Path, default=None, help="Render offscreen MP4 video to this path and exit")
    parser.add_argument("--camera", choices=["iso", "top", "side", "big_yaw"], default="iso", help="Camera for offscreen render")
    parser.add_argument("--duration", type=float, default=4.5, help="Duration (s) for offscreen snapshot/video render")
    parser.add_argument("--fps", type=int, default=30, help="Frame rate for offscreen video")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    needs_rebuild = args.rebuild_xml or not args.xml.exists()
    if not needs_rebuild:
        try:
            needs_rebuild = "chassis_free" not in args.xml.read_text(encoding="utf-8")
        except OSError:
            needs_rebuild = True
    if needs_rebuild:
        build_mjcf(args.model_dir, args.xml, use_decimated=not args.full_mesh)

    cfg = load_config_from_sentry_yaml(args.sentry_yaml)
    if args.move_speed is not None:
        cfg.chassis_motion.base_speed_mps = args.move_speed
    if args.sprint_speed is not None:
        cfg.chassis_motion.sprint_speed_mps = args.sprint_speed
    if args.move_accel is not None:
        cfg.chassis_motion.cmd_accel_mps2 = args.move_accel
    if args.move_decel is not None:
        cfg.chassis_motion.cmd_decel_mps2 = args.move_decel
    if args.pid_wheel_p is not None:
        cfg.chassis_motion.pid_wheel_p = args.pid_wheel_p
    if args.pid_velocity_p is not None:
        cfg.chassis_motion.pid_velocity_p = args.pid_velocity_p
    if args.pid_omega_p is not None:
        cfg.chassis_motion.pid_omega_p = args.pid_omega_p
    if args.mu_long is not None:
        cfg.chassis_motion.mu_long = args.mu_long
    if args.mu_lat is not None:
        cfg.chassis_motion.mu_lat = args.mu_lat
    if args.contact_k is not None:
        cfg.chassis_motion.contact_k_n_per_m = args.contact_k
    if args.contact_c is not None:
        cfg.chassis_motion.contact_c_n_s_per_m = args.contact_c
    if args.big_yaw_period is not None:
        cfg.patrol.big_yaw_period_s = args.big_yaw_period
    if args.small_yaw_amp_deg is not None:
        cfg.patrol.small_yaw_amplitude_rad = math.radians(args.small_yaw_amp_deg)
    if args.small_yaw_period is not None:
        cfg.patrol.small_yaw_period_s = args.small_yaw_period
    if args.pitch_amp_deg is not None:
        cfg.patrol.pitch_amplitude_rad = math.radians(args.pitch_amp_deg)
    if args.pitch_period is not None:
        cfg.patrol.pitch_period_s = args.pitch_period
    if args.pitch_turn_fraction is not None:
        if not (0.0 < args.pitch_turn_fraction <= 1.0):
            raise SystemExit("--pitch-turn-fraction must be in (0, 1]")
        cfg.patrol.pitch_turn_fraction = args.pitch_turn_fraction
    if args.coupling_ff:
        cfg.yaw_disturbance.enabled = True
    if args.pitch_limit:
        cfg.apply_firmware_pitch_limit = True

    rotor_param = load_chassis_rotor_config(args.sentry_yaml)

    model = mujoco.MjModel.from_xml_path(str(args.xml))
    dynamics_mode = args.mode == "dynamics"

    if args.snapshot_dir is not None or args.render_video is not None:
        run_offscreen_render(
            model=model,
            cfg=cfg,
            chassis_spin=args.chassis_spin,
            dynamics_mode=dynamics_mode,
            duration_s=args.duration,
            snapshot_dir=args.snapshot_dir,
            video_path=args.render_video,
            camera_name=args.camera,
            fps=args.fps,
            rotor_param=rotor_param,
            variable_rotor=args.variable_rotor,
            rotor_seed=args.rotor_seed,
            move_profile=args.move_profile,
            move_duration_s=args.move_duration,
            follow_cam=not args.no_follow_cam,
            csv_path=args.csv,
        )
    else:
        run_interactive(
            model=model,
            cfg=cfg,
            initial_chassis_spin=args.chassis_spin,
            dynamics_mode=dynamics_mode,
            rotor_param=rotor_param,
            initial_variable_rotor=args.variable_rotor,
            rotor_seed=args.rotor_seed,
            move_profile=args.move_profile,
            move_duration_s=args.move_duration,
            follow_cam=not args.no_follow_cam,
            csv_path=args.csv,
        )


if __name__ == "__main__":
    main()

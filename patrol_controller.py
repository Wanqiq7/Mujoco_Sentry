#!/usr/bin/env python3
"""Faithful Python port of PLDX_Template_mc02 Gimbal patrol mode & controllers.

Source of truth in /home/wanqiq/Sentry/PLDX_Template_mc02:
  - Modules/GUET-PLDX/Gimbal/Gimbal.hpp  (Patrol planner, PitchLimit, SolveLegacyPitch,
                                          UpdateYawDisturbance, ZYX IMU yaw-rate transform)
  - Modules/GUET-PLDX/Gimbal/YawSmc.hpp  (FTSMC / QDU sliding-mode yaw controller)
  - Middlewares/Third_Party/LibXR/src/utils/cycle_value.hpp & pid.hpp
  - User/RobotConfig/sentry.yaml         (Production patrol & small-yaw SMC parameters)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import re
from typing import Optional

import numpy as np

from chassis_motion import (
    ChassisMotionController,
    ChassisMotionParam,
    ChassisMotionState,
    SlopeCompensation,
    GroundContactModel,
    inverse_kinematics,
    rotate_world_to_body,
)


TWO_PI = 2.0 * math.pi
DEFAULT_SENTRY_YAML = Path(
    "/home/wanqiq/Sentry/PLDX_Template_mc02/User/RobotConfig/sentry.yaml"
)


def cycle_wrap(angle: float) -> float:
    """LibXR::CycleValue<float>::Calculate — normalize angle into [0, 2*pi)."""
    val = math.fmod(angle, TWO_PI)
    if val < 0.0:
        val += TWO_PI
    return val


def cycle_diff(a: float, b: float) -> float:
    """LibXR::CycleValue<float>(a) - b — shortest signed difference in [-pi, pi)."""
    ans = cycle_wrap(a) - cycle_wrap(b)
    while ans >= math.pi:
        ans -= TWO_PI
    while ans < -math.pi:
        ans += TWO_PI
    return ans


def wrap_pm_pi(angle: float) -> float:
    """Wrap angle into [-pi, pi) for display."""
    return cycle_diff(angle, 0.0)


def quat_to_zyx_euler(quat_wxyz: np.ndarray) -> tuple[float, float, float]:
    """Convert MuJoCo quaternion (w, x, y, z) to intrinsic ZYX Euler (roll, pitch, yaw)."""
    w, x, y, z = float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3])
    # Rotation matrix entries needed for ZYX Euler
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r10 = 2.0 * (x * y + w * z)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)

    yaw = math.atan2(r10, r00)
    pitch = math.asin(max(-1.0, min(1.0, -r20)))
    roll = math.atan2(r21, r22)
    return roll, pitch, yaw


@dataclass
class PatrolParam:
    """Matches Gimbal::PatrolParam & User/RobotConfig/sentry.yaml."""

    big_yaw_period_s: float = 4.0                  # +90 deg/s world frame
    small_yaw_amplitude_rad: float = 0.6108652382  # ±35 deg mechanical relative sweep
    small_yaw_period_s: float = 1.5                # Full back-and-forth cycle
    pitch_amplitude_rad: float = 0.3490658504      # ±20 deg around world pitch = 0
    # 1.15 s is coprime with the 1.5 s small-yaw (30:23) and 4.0 s big-yaw
    # (80:23) cycles, so every small-yaw revolution samples a different Pitch
    # height instead of locking into a fixed 1:1 blind zone.
    pitch_period_s: float = 1.15                   # Rounded-triangle Pitch period
    pitch_turn_fraction: float = 0.2               # Turnaround share of each cycle, (0, 1]


@dataclass
class PatrolPitchReference:
    """Matches Gimbal::PatrolPitchReference."""

    position_rad: float = 0.0
    velocity_rad_s: float = 0.0
    acceleration_rad_s2: float = 0.0


def evaluate_patrol_pitch(
    elapsed_s: float,
    amplitude_rad: float,
    period_s: float,
    turn_fraction: float,
) -> PatrolPitchReference:
    """Exact port of Gimbal::EvaluatePatrolPitch (Gimbal.hpp:1419-1449).

    Rounded-triangle (trapezoidal-velocity) profile: a steady sweep across the
    central elevation band with parabolic turnarounds at ±amplitude.
    ``turn_fraction`` of each quarter-period is spent in turnaround; 0.2 gives
    80% constant-speed cruise and 20% parabolic reversal.
    """
    if not (0.0 < turn_fraction <= 1.0):
        raise ValueError(f"pitch_turn_fraction must be in (0, 1], got {turn_fraction}")
    quarter = 0.25 * period_s
    blend = turn_fraction * quarter
    cruise_rate = amplitude_rad / (quarter - 0.5 * blend)
    turn_accel = cruise_rate / blend
    phase = math.fmod(elapsed_s, period_s)
    if phase < 0.0:
        phase += period_s
    if phase < quarter - blend:
        return PatrolPitchReference(cruise_rate * phase, cruise_rate, 0.0)
    if phase < quarter + blend:
        s = phase - quarter
        return PatrolPitchReference(
            amplitude_rad - 0.5 * turn_accel * s * s, -turn_accel * s, -turn_accel
        )
    if phase < 3.0 * quarter - blend:
        return PatrolPitchReference(cruise_rate * (2.0 * quarter - phase), -cruise_rate, 0.0)
    if phase < 3.0 * quarter + blend:
        s = phase - 3.0 * quarter
        return PatrolPitchReference(
            -amplitude_rad + 0.5 * turn_accel * s * s, turn_accel * s, turn_accel
        )
    return PatrolPitchReference(cruise_rate * (phase - period_s), cruise_rate, 0.0)


@dataclass
class YawSmcParam:
    """Matches YawSmc::Param in Modules/GUET-PLDX/Gimbal/YawSmc.hpp."""

    c: float = 16.572139
    k: float = 7.632443
    epsilon: float = 6.575385
    q: float = 21.0
    p: float = 27.0
    error_deadband_rad: float = 0.0
    ftsmc_switch_rad: float = 0.25
    sat_boundary: float = 0.058067
    ftsmc_enable: bool = True


@dataclass
class PidParam:
    """Matches LibXR::PID<float>::Param."""

    k: float = 1.0
    p: float = 0.0
    i: float = 0.0
    d: float = 0.0
    i_limit: float = 0.0
    out_limit: float = 0.0
    cycle: bool = False


@dataclass
class YawDisturbanceParam:
    """Matches Gimbal::YawDisturbanceParam (Real 360_asm.urdf unfolded config)."""

    enabled: bool = False
    a_kg_m2: float = 0.00457634931052
    b_kg_m2: float = -0.00126976799279
    small_yaw_sign: float = 1.0
    small_yaw_offset_rad: float = 0.0
    filter_time_constant_s: float = 0.02


@dataclass
class GimbalSimConfig:
    """Complete patrol + controller config loaded from sentry.yaml with sim-tuned fills
    for the axes that are still 0/placeholder in sentry.yaml (big yaw SMC, pitch PID)."""

    patrol: PatrolParam = field(default_factory=PatrolParam)
    # Chassis translation (WASD / scripted profiles): CAD geometry + mass, Omni
    # torque-level control and the analytic four-point wheel-ground contact.
    chassis_motion: ChassisMotionParam = field(default_factory=ChassisMotionParam)
    # Small Yaw uses the ACTUAL tuned gains from sentry.yaml!
    syaw_smc: YawSmcParam = field(default_factory=YawSmcParam)
    syaw_torque_limit_nm: float = 2.223
    j_syaw: float = 0.0395300984
    small_yaw_min_rad: float = -0.6981317008  # -40 deg
    small_yaw_max_rad: float = 0.6981317008   # +40 deg

    # Big Yaw in sentry.yaml has placeholder c=k=eps=0, j_yaw=0.0.
    # For dynamic MuJoCo visualization we use the true CAD unfolded yaw inertia
    # (0.1731 kg*m^2) and well-damped YawSmc gains.
    big_yaw_smc: YawSmcParam = field(
        default_factory=lambda: YawSmcParam(
            c=16.0,
            k=24.0,
            epsilon=3.0,
            q=21.0,
            p=27.0,
            error_deadband_rad=0.0,
            ftsmc_switch_rad=0.15,
            sat_boundary=0.10,
            ftsmc_enable=True,
        )
    )
    big_yaw_torque_limit_nm: float = 12.0
    j_yaw_cad: float = 0.17313183

    # Pitch in sentry.yaml has placeholder p=1.0, pit_lc=0.6.
    # Use the exact Gimbal.hpp cascade PID + gravity/inertia feedforward structure
    # with CAD-consistent gravity torque (m=1.24553 kg, cx=0.08009 m, cz=0.00402 m)
    # and clean tracking gains.
    pid_pit_angle: PidParam = field(
        default_factory=lambda: PidParam(k=1.0, p=22.0, i=0.0, d=0.0, i_limit=0.0, out_limit=15.0, cycle=True)
    )
    pid_pit_omega: PidParam = field(
        default_factory=lambda: PidParam(k=1.0, p=0.42, i=1.2, d=0.0, i_limit=2.0, out_limit=10.0, cycle=False)
    )
    j_pit: float = 0.01609
    # Exact CAD gravity torque vector for small_pitch:
    # tau_grav(app_pitch) = m*g*(cx*cos(app_pitch) - cz*sin(app_pitch))
    pit_grav_cos_nm: float = 1.24553046 * 9.81 * 0.08009154  # +0.97861 Nm
    pit_grav_sin_nm: float = 1.24553046 * 9.81 * 0.00401874  # +0.04910 Nm
    pitch_min_rad: float = -0.436332313  # From sentry.yaml (-25 deg)
    pitch_max_rad: float = 0.6108652382  # From sentry.yaml (+35 deg)
    apply_firmware_pitch_limit: bool = False  # Toggleable with 'L' to inspect PitchLimit clip

    # Fold linkage hold at normal unfolded angle (-1.6 rad)
    fold_target_rad: float = -1.6
    fold_kp: float = 65.0
    fold_kd: float = 4.0
    fold_torque_limit_nm: float = 15.0

    # Dual-yaw inertial coupling feedforward (docs/yaw-disturbance/cad-model.md)
    yaw_disturbance: YawDisturbanceParam = field(default_factory=YawDisturbanceParam)

    # Record where parameters came from
    config_source: str = "defaults"


def load_config_from_sentry_yaml(yaml_path: Path = DEFAULT_SENTRY_YAML) -> GimbalSimConfig:
    """Zero-dependency extractor for patrol & gimbal params from PLDX sentry.yaml."""
    cfg = GimbalSimConfig()
    if not yaml_path.exists():
        return cfg

    text = yaml_path.read_text(encoding="utf-8")

    def find_float(pattern: str, block: str) -> Optional[float]:
        m = re.search(pattern, block)
        return float(m.group(1)) if m else None

    def find_bool(pattern: str, block: str) -> Optional[bool]:
        m = re.search(pattern, block)
        return m.group(1).lower() == "true" if m else None

    # Extract patrol block
    patrol_m = re.search(r"patrol:\s*#?[^\n]*\n((?:\s{8,}[^\n]*\n)+)", text)
    if patrol_m:
        pb = patrol_m.group(1)
        for field_name in (
            "big_yaw_period_s",
            "small_yaw_amplitude_rad",
            "small_yaw_period_s",
            "pitch_amplitude_rad",
            "pitch_period_s",
            "pitch_turn_fraction",
        ):
            val = find_float(rf"{field_name}:\s*([+-]?[0-9.eE+-]+)", pb)
            if val is not None:
                setattr(cfg.patrol, field_name, val)
        # Gimbal rejects SET_MODE_AUTOPATROL outside (0, 1]; fall back to the
        # firmware default rather than dividing by zero.
        if not (0.0 < cfg.patrol.pitch_turn_fraction <= 1.0):
            cfg.patrol.pitch_turn_fraction = 0.2

    # Extract manual.syaw_smc block (first occurrence under manual:)
    manual_m = re.search(r"manual:\s*#?[^\n]*\n(.*?)(?=\n\s{6}auto_aim:)", text, re.S)
    if manual_m:
        mb = manual_m.group(1)
        smc_m = re.search(r"syaw_smc:\s*\n((?:\s{10,}[^\n]*\n)+)", mb)
        if smc_m:
            sb = smc_m.group(1)
            for fname in ("c", "k", "epsilon", "q", "p", "error_deadband_rad", "ftsmc_switch_rad", "sat_boundary"):
                val = find_float(rf"\b{fname}:\s*([+-]?[0-9.eE+-]+)", sb)
                if val is not None:
                    setattr(cfg.syaw_smc, fname, val)
            bval = find_bool(r"\bftsmc_enable:\s*(true|false)", sb)
            if bval is not None:
                cfg.syaw_smc.ftsmc_enable = bval

    # Extract scalar gimbal limits & inertias
    for yaml_key, attr in [
        ("syaw_torque_limit_nm", "syaw_torque_limit_nm"),
        ("j_syaw", "j_syaw"),
        ("small_yaw_min_rad", "small_yaw_min_rad"),
        ("small_yaw_max_rad", "small_yaw_max_rad"),
        ("pitch_min_rad", "pitch_min_rad"),
        ("pitch_max_rad", "pitch_max_rad"),
    ]:
        val = find_float(rf"^\s*{yaml_key}:\s*([+-]?[0-9.eE+-]+)", text)
        if val is not None:
            setattr(cfg, attr, val)

    # Extract yaw_disturbance block
    dist_m = re.search(r"yaw_disturbance:\s*\n((?:\s{8,}[^\n]*\n)+)", text)
    if dist_m:
        db = dist_m.group(1)
        for fname in ("a_kg_m2", "b_kg_m2", "small_yaw_sign", "small_yaw_offset_rad", "filter_time_constant_s"):
            val = find_float(rf"\b{fname}:\s*([+-]?[0-9.eE+-]+)", db)
            if val is not None:
                setattr(cfg.yaw_disturbance, fname, val)
        bval = find_bool(r"\benabled:\s*(true|false)", db)
        if bval is not None:
            cfg.yaw_disturbance.enabled = bval

    cfg.config_source = str(yaml_path)
    return cfg


class YawSmc:
    """Exact port of Modules/GUET-PLDX/Gimbal/YawSmc.hpp."""

    MIN_TERMINAL_EXPONENT_TERM = 1e-6
    MIN_SAT_BOUNDARY = 1e-9

    def __init__(self, param: YawSmcParam, torque_limit_nm: float, cyclic: bool = True):
        self.config = param
        self.torque_limit_nm = float(torque_limit_nm)
        self.cyclic = cyclic

    def _sat(self, surface: float) -> float:
        if self.config.sat_boundary <= self.MIN_SAT_BOUNDARY:
            return float((surface > 0.0) - (surface < 0.0))
        return max(-1.0, min(1.0, surface / self.config.sat_boundary))

    def calculate(
        self,
        ref_theta: float,
        ref_omega: float,
        ref_alpha: float,
        fb_theta: float,
        fb_omega: float,
        j_kg_m2: float,
        extra_torque_nm: float = 0.0,
    ) -> float:
        error_rad = cycle_diff(fb_theta, ref_theta) if self.cyclic else (fb_theta - ref_theta)
        abs_error_rad = abs(error_rad)
        torque_nm = 0.0
        cfg = self.config
        if not (abs_error_rad < cfg.error_deadband_rad):
            rate_error = fb_omega - ref_omega
            use_terminal = (
                cfg.ftsmc_enable
                and cfg.q > self.MIN_TERMINAL_EXPONENT_TERM
                and cfg.p > self.MIN_TERMINAL_EXPONENT_TERM
                and cfg.q < cfg.p
                and cfg.ftsmc_switch_rad > cfg.error_deadband_rad
                and abs_error_rad >= cfg.ftsmc_switch_rad
            )
            surface = cfg.c * error_rad + rate_error
            equivalent_accel = -cfg.c * rate_error
            if use_terminal:
                exponent = cfg.q / cfg.p
                signed_power = math.copysign(abs_error_rad ** exponent, error_rad)
                surface = rate_error + cfg.c * signed_power
                equivalent_accel = (
                    -cfg.c * exponent * (abs_error_rad ** (exponent - 1.0)) * rate_error
                )
            torque_nm = j_kg_m2 * (
                ref_alpha + equivalent_accel - cfg.k * surface - cfg.epsilon * self._sat(surface)
            )

        total = torque_nm + extra_torque_nm
        return max(-self.torque_limit_nm, min(self.torque_limit_nm, total))


class LibXrPid:
    """Faithful port of LibXR::PID<float> (used for Pitch cascade loop)."""

    PID_SIGMA = 1e-6

    def __init__(self, param: PidParam):
        self.param = param
        self.reset()

    def reset(self) -> None:
        self.i_state = 0.0
        self.last_fb = 0.0
        self.last_out = 0.0
        self.feed_forward = 0.0
        self.primed = False

    def set_feedforward(self, ff: float) -> None:
        self.feed_forward = float(ff)

    def calculate(self, sp: float, fb: float, dt: float, fb_dot: Optional[float] = None) -> float:
        if not (math.isfinite(sp) and math.isfinite(fb) and math.isfinite(dt) and dt > 0.0):
            return self.last_out
        p = self.param
        err = cycle_diff(sp, fb) if p.cycle else (sp - fb)
        e_k = err * p.k
        if fb_dot is None:
            fb_dot = (fb - self.last_fb) / dt if self.primed else 0.0
        self.last_fb = fb
        self.primed = True
        fb_d_k = fb_dot * p.k
        out_pd = e_k * p.p - fb_d_k * p.d

        if p.i > self.PID_SIGMA and p.i_limit > self.PID_SIGMA:
            i_cand = max(-p.i_limit, min(p.i_limit, self.i_state + e_k * dt))
            accept = True
            if p.out_limit > self.PID_SIGMA:
                out_before = out_pd + self.i_state * p.i + self.feed_forward
                out_after = out_pd + i_cand * p.i + self.feed_forward
                if abs(out_before) > p.out_limit and abs(out_after) > abs(out_before):
                    accept = False
            if accept:
                self.i_state = i_cand
        else:
            self.i_state = 0.0

        out = out_pd + self.i_state * p.i + self.feed_forward
        if p.out_limit > self.PID_SIGMA:
            out = max(-p.out_limit, min(p.out_limit, out))
        self.last_out = out
        return out


@dataclass
class PatrolReference:
    """Instantaneous world-frame & joint-frame patrol targets from Gimbal.hpp."""

    big_world_yaw_rad: float
    big_world_yaw_rate_rad_s: float
    small_world_yaw_rad: float
    small_world_yaw_rate_rad_s: float
    small_rel_yaw_rad: float
    small_rel_yaw_rate_rad_s: float
    world_pitch_rad: float
    world_pitch_rate_rad_s: float
    world_pitch_accel_rad_s2: float
    forward_phase: bool
    patrol_sweep_rate_rad_s: float
    forward_time_s: float
    backward_time_s: float
    yaw_phase_s: float
    pitch_elapsed_s: float


class WorldFramePatrolPlanner:
    """Line-for-line port of Gimbal::ParseCMD() SET_MODE_AUTOPATROL (Gimbal.hpp:594-710).

    Guarantees equal forward & backward world-frame boresight sweep speed ±Vs
    while Big Yaw rotates continuously at Vb = 2*pi/Tb and Small Yaw reciprocates
    inside [-A, +A] over full cycle period T.
    """

    def __init__(self, param: PatrolParam):
        self.param = param
        self.initialized = False
        self.patrol_elapsed_s = 0.0
        self.patrol_yaw_phase_s = 0.0
        self.patrol_relative_ref = 0.0
        self.patrol_sweep_rate = 0.0
        self.patrol_forward_time_s = 0.0
        self.target_big_world_yaw = 0.0
        self.target_world_yaw = 0.0
        self.target_world_pitch = 0.0
        self.big_rate = 0.0
        self._recompute_kinematics()

    def _recompute_kinematics(self) -> None:
        p = self.param
        if p.pitch_period_s <= 0.0 or not (0.0 < p.pitch_turn_fraction <= 1.0):
            raise ValueError(
                "pitch_period_s must be > 0 and pitch_turn_fraction in (0, 1]"
            )
        self.big_rate = TWO_PI / p.big_yaw_period_s
        joint_rate = 4.0 * p.small_yaw_amplitude_rad / p.small_yaw_period_s
        self.patrol_sweep_rate = (joint_rate + math.hypot(joint_rate, 2.0 * self.big_rate)) / 2.0
        self.patrol_forward_time_s = (
            p.small_yaw_period_s * (1.0 + self.big_rate / self.patrol_sweep_rate) / 2.0
        )

    def reset(
        self,
        big_world_yaw_rad: float,
        small_world_yaw_rad: float,
        small_rel_yaw_rad: float,
    ) -> PatrolReference:
        """Initialize patrol phase from current pose (ADR 0001 Q13-A, Gimbal.hpp:594-620)."""
        self._recompute_kinematics()
        p = self.param
        self.patrol_elapsed_s = 0.0
        # Clamp initial relative angle into [-A, +A] to guard against slight start overshoot
        q0 = max(-p.small_yaw_amplitude_rad, min(p.small_yaw_amplitude_rad, small_rel_yaw_rad))
        self.patrol_relative_ref = q0
        self.patrol_yaw_phase_s = (q0 + p.small_yaw_amplitude_rad) / (
            self.patrol_sweep_rate - self.big_rate
        )
        self.target_big_world_yaw = cycle_wrap(big_world_yaw_rad)
        self.target_world_yaw = cycle_wrap(small_world_yaw_rad)
        self.target_world_pitch = 0.0
        self.initialized = True
        return self._current_reference()

    def step(self, dt: float) -> PatrolReference:
        """Advance patrol trajectory by dt seconds (Gimbal.hpp:663-709)."""
        if not self.initialized:
            raise RuntimeError("Call reset() before step().")
        if not (math.isfinite(dt) and dt > 0.0):
            return self._current_reference()

        p = self.param
        self.patrol_yaw_phase_s = math.fmod(self.patrol_yaw_phase_s + dt, p.small_yaw_period_s)
        forward = self.patrol_yaw_phase_s < self.patrol_forward_time_s
        if forward:
            relative_ref = (
                -p.small_yaw_amplitude_rad
                + 2.0 * p.small_yaw_amplitude_rad * self.patrol_yaw_phase_s / self.patrol_forward_time_s
            )
        else:
            backward_time = p.small_yaw_period_s - self.patrol_forward_time_s
            relative_ref = (
                p.small_yaw_amplitude_rad
                - 2.0
                * p.small_yaw_amplitude_rad
                * (self.patrol_yaw_phase_s - self.patrol_forward_time_s)
                / backward_time
            )

        self.target_big_world_yaw = cycle_wrap(self.target_big_world_yaw + self.big_rate * dt)
        self.target_world_yaw = cycle_wrap(
            self.target_world_yaw + self.big_rate * dt + (relative_ref - self.patrol_relative_ref)
        )
        self.patrol_relative_ref = relative_ref

        self.patrol_elapsed_s = math.fmod(self.patrol_elapsed_s + dt, p.pitch_period_s)
        pitch_ref = evaluate_patrol_pitch(
            self.patrol_elapsed_s,
            p.pitch_amplitude_rad,
            p.pitch_period_s,
            p.pitch_turn_fraction,
        )
        self.target_world_pitch = pitch_ref.position_rad
        return self._current_reference()

    def _current_reference(self) -> PatrolReference:
        p = self.param
        forward = self.patrol_yaw_phase_s < self.patrol_forward_time_s
        small_world_rate = self.patrol_sweep_rate if forward else -self.patrol_sweep_rate
        small_rel_rate = small_world_rate - self.big_rate
        pitch_ref = evaluate_patrol_pitch(
            self.patrol_elapsed_s,
            p.pitch_amplitude_rad,
            p.pitch_period_s,
            p.pitch_turn_fraction,
        )
        return PatrolReference(
            big_world_yaw_rad=self.target_big_world_yaw,
            big_world_yaw_rate_rad_s=self.big_rate,
            small_world_yaw_rad=self.target_world_yaw,
            small_world_yaw_rate_rad_s=small_world_rate,
            small_rel_yaw_rad=self.patrol_relative_ref,
            small_rel_yaw_rate_rad_s=small_rel_rate,
            world_pitch_rad=pitch_ref.position_rad,
            world_pitch_rate_rad_s=pitch_ref.velocity_rad_s,
            world_pitch_accel_rad_s2=pitch_ref.acceleration_rad_s2,
            forward_phase=forward,
            patrol_sweep_rate_rad_s=self.patrol_sweep_rate,
            forward_time_s=self.patrol_forward_time_s,
            backward_time_s=p.small_yaw_period_s - self.patrol_forward_time_s,
            yaw_phase_s=self.patrol_yaw_phase_s,
            pitch_elapsed_s=self.patrol_elapsed_s,
        )


class YawDisturbanceEstimator:
    """Port of Gimbal::UpdateYawDisturbance() (Gimbal.hpp:1838-1877)."""

    def __init__(self, param: YawDisturbanceParam):
        self.param = param
        self.reset()

    def reset(self) -> None:
        self.initialized = False
        self.ready = False
        self.prev_omega = 0.0
        self.omega = 0.0
        self.alpha_raw = 0.0
        self.alpha_filtered = 0.0
        self.tau_alpha_nm = 0.0
        self.tau_omega_nm = 0.0
        self.candidate_nm = 0.0

    def update(self, big_world_yaw_rate: float, small_rel_yaw_rad: float, dt: float) -> float:
        cfg = self.param
        if self.initialized and dt > 0.0:
            self.prev_omega = self.omega
            self.alpha_raw = (big_world_yaw_rate - self.prev_omega) / dt
            gain = dt / (cfg.filter_time_constant_s + dt)
            self.alpha_filtered += gain * (self.alpha_raw - self.alpha_filtered)
            self.ready = True
        self.omega = big_world_yaw_rate
        self.initialized = True

        q_cad = cfg.small_yaw_sign * small_rel_yaw_rad + cfg.small_yaw_offset_rad
        sq, cq = math.sin(q_cad), math.cos(q_cad)
        self.tau_alpha_nm = (cfg.a_kg_m2 * cq - cfg.b_kg_m2 * sq) * self.alpha_filtered
        self.tau_omega_nm = (cfg.a_kg_m2 * sq + cfg.b_kg_m2 * cq) * (self.omega ** 2)
        self.candidate_nm = cfg.small_yaw_sign * (self.tau_alpha_nm + self.tau_omega_nm)
        return self.candidate_nm if (cfg.enabled and self.ready) else 0.0


def apply_pitch_limit(
    target_pit: float,
    now_euler_pitch: float,
    now_motor_angle: float,
    motor_max: float,
    motor_min: float,
    sign: float = 1.0,
) -> float:
    """Port of Gimbal::PitchLimit() (Gimbal.hpp:1822-1836)."""
    if motor_max == 0.0 and motor_min == 0.0:
        return target_pit
    b0 = now_euler_pitch + cycle_diff(motor_min, now_motor_angle) / sign
    b1 = now_euler_pitch + cycle_diff(motor_max, now_motor_angle) / sign
    return max(min(b0, b1), min(max(b0, b1), target_pit))


@dataclass
class GimbalTelemetry:
    """Full snapshot of state, reference, errors, and torques at one control step."""

    sim_time_s: float
    ref: PatrolReference
    # Measured world / IMU quantities
    chassis_yaw_rad: float
    chassis_omega_rad_s: float
    big_world_yaw_rad: float
    big_world_yaw_rate_rad_s: float
    small_world_yaw_rad: float
    small_world_yaw_rate_rad_s: float
    small_rel_yaw_rad: float
    small_rel_yaw_rate_rad_s: float
    world_pitch_rad: float
    world_pitch_rate_rad_s: float
    pitch_target_limited_rad: float
    fold_angle_rad: float
    mimic_err_rad: float
    # Control outputs
    tau_big_yaw_nm: float
    tau_small_yaw_nm: float
    tau_pitch_nm: float
    tau_fold_nm: float
    tau_coupling_candidate_nm: float
    tau_coupling_injected_nm: float
    # Tracking errors
    err_big_yaw_rad: float
    err_small_world_yaw_rad: float
    err_small_rel_yaw_rad: float
    err_pitch_rad: float
    # Chassis translation / ground contact (WASD movement test)
    chassis_x_m: float = 0.0
    chassis_y_m: float = 0.0
    chassis_roll_rad: float = 0.0
    chassis_pitch_rad: float = 0.0
    chassis_vx_world_mps: float = 0.0
    chassis_vy_world_mps: float = 0.0
    chassis_speed_error_mps: float = 0.0
    cmd_vx_world_mps: float = 0.0
    cmd_vy_world_mps: float = 0.0
    cmd_vx_body_mps: float = 0.0
    cmd_vy_body_mps: float = 0.0
    cmd_wz_rad_s: float = 0.0
    wheel_omega_rad_s: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    wheel_omega_setpoint_rad_s: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    wheel_slip_ratio: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    wheel_torque_nm: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    force_saturated: bool = False
    torque_saturated: bool = False
    wheel_speed_saturated: bool = False
    power_w: float = 0.0
    slope: SlopeCompensation = SlopeCompensation()
    rotor_transitioning: bool = False
    rotor_transition_progress: float = 0.0
    freeze_patrol: bool = False


class SentryPatrolController:
    """Full closed-loop patrol controller binding PLDX_Template_mc02 logic to MuJoCo."""

    WHEEL_RADIAL_DIST_M = 0.24189809
    WHEEL_RADIUS_M = 0.06298

    def __init__(self, model, cfg: GimbalSimConfig):
        import mujoco

        self.mj = mujoco
        self.model = model
        self.cfg = cfg

        self.planner = WorldFramePatrolPlanner(cfg.patrol)
        self.big_yaw_smc = YawSmc(cfg.big_yaw_smc, cfg.big_yaw_torque_limit_nm, cyclic=True)
        self.small_yaw_smc = YawSmc(cfg.syaw_smc, cfg.syaw_torque_limit_nm, cyclic=True)
        self.pid_pit_angle = LibXrPid(cfg.pid_pit_angle)
        self.pid_pit_omega = LibXrPid(cfg.pid_pit_omega)
        self.disturbance = YawDisturbanceEstimator(cfg.yaw_disturbance)
        self._last_pit_pos_speed = 0.0
        self._pit_ref_primed = False

        # Cache MuJoCo IDs & sensor slices
        def jid(name: str) -> int:
            return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)

        def aid(name: str) -> int:
            return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)

        def sslice(name: str) -> slice:
            sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
            adr = model.sensor_adr[sid]
            dim = model.sensor_dim[sid]
            return slice(adr, adr + dim)

        self.j_chassis_free = jid("chassis_free")
        self.bid_chassis = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, "chassis_turntable"
        )
        self.j_big_yaw = jid("360_ref_ref1_frame")
        self.j_small_yaw = jid("yaw_joint1")
        self.j_fold = jid("yaw_joint2")
        self.j_mimic3 = jid("yaw_joint3")
        self.j_mimic4 = jid("yaw_joint4")
        self.j_pitch = jid("yaw_joint5")

        self.act_wheels = [aid(f"wheel_torque_{i}") for i in range(1, 5)]
        self.wheel_joint_ids = [
            jid(name)
            for name in ("360_joint1", "360_joint2", "360_joint3", "360_joint4")
        ]
        self.wheel_dof = [int(model.jnt_dofadr[j]) for j in self.wheel_joint_ids]
        self.wheel_qpos = [int(model.jnt_qposadr[j]) for j in self.wheel_joint_ids]
        self.motion = ChassisMotionController(cfg.chassis_motion)
        self.contact = GroundContactModel(model, cfg.chassis_motion, self.bid_chassis)
        self._freeze_patrol = False
        self._last_ref: Optional[PatrolReference] = None
        self.rotor_transitioning = False
        self.rotor_transition_progress = 0.0
        self.act_big_yaw = aid("motor_big_yaw")
        self.act_small_yaw = aid("motor_small_yaw")
        self.act_fold = aid("motor_fold")
        self.act_pitch = aid("motor_pitch")

        self.s_big_quat = sslice("big_yaw_imu_quat")
        self.s_big_gyro = sslice("big_yaw_imu_gyro")
        self.s_gimbal_quat = sslice("gimbal_imu_quat")
        self.s_gimbal_gyro = sslice("gimbal_imu_gyro")
        self.s_enc_syaw_pos = sslice("enc_small_yaw_pos")
        self.s_enc_syaw_vel = sslice("enc_small_yaw_vel")
        self.s_enc_fold_pos = sslice("enc_fold_pos")
        self.s_enc_fold_vel = sslice("enc_fold_vel")
        self.s_enc_pit_pos = sslice("enc_pitch_pos")
        self.s_enc_pit_vel = sslice("enc_pitch_vel")

        self.last_telemetry: Optional[GimbalTelemetry] = None

    def _read_sensors(self, data):
        # Virtual DM-IMU-L1 on yaw_base (big yaw rotating side)
        b_roll, b_pitch, b_yaw = quat_to_zyx_euler(data.sensordata[self.s_big_quat])
        b_gyro = data.sensordata[self.s_big_gyro]
        # Exact Gimbal.hpp lines 911-913
        big_world_yaw_rate = (
            b_gyro[1] * math.sin(b_roll) + b_gyro[2] * math.cos(b_roll)
        ) / math.cos(b_pitch)

        # Virtual BMI088 on small_pitch (exact Gimbal.hpp lines 431, 438, 2023-2025)
        g_roll, g_pitch_zyx, g_yaw = quat_to_zyx_euler(data.sensordata[self.s_gimbal_quat])
        g_gyro = data.sensordata[self.s_gimbal_gyro]
        app_pitch = -g_pitch_zyx          # positive = nose UP
        app_gyro_y = -float(g_gyro[1])    # positive = nose UP
        g_gyro_z = float(g_gyro[2])
        small_world_yaw_rate = (
            -app_gyro_y * math.sin(g_roll) + g_gyro_z * math.cos(g_roll)
        ) / math.cos(app_pitch)

        syaw_rel = float(data.sensordata[self.s_enc_syaw_pos][0])
        syaw_vel = float(data.sensordata[self.s_enc_syaw_vel][0])
        fold_pos = float(data.sensordata[self.s_enc_fold_pos][0])
        fold_vel = float(data.sensordata[self.s_enc_fold_vel][0])
        pit_joint = float(data.sensordata[self.s_enc_pit_pos][0])
        # Application pitch relative angle: 0 at horizontal (yaw_joint5 = +1.6 rad), positive nose UP
        pit_rel = -(pit_joint - 1.6)

        free_qadr = int(self.model.jnt_qposadr[self.j_chassis_free])
        c_quat = data.qpos[free_qadr + 3 : free_qadr + 7]
        c_roll, c_pitch, chassis_yaw = quat_to_zyx_euler(c_quat)
        cvel = data.cvel[self.bid_chassis]
        chassis_omega = float(cvel[2])
        chassis_vx_world = float(cvel[3])
        chassis_vy_world = float(cvel[4])
        chassis_x = float(data.qpos[free_qadr])
        chassis_y = float(data.qpos[free_qadr + 1])
        wheel_omega = tuple(float(data.qvel[d]) for d in self.wheel_dof)

        q2 = float(data.qpos[self.model.jnt_qposadr[self.j_fold]])
        q3 = float(data.qpos[self.model.jnt_qposadr[self.j_mimic3]])
        q4 = float(data.qpos[self.model.jnt_qposadr[self.j_mimic4]])
        mimic_err = max(abs(q3 - q2), abs(q4 - q2))

        return {
            "chassis_yaw": chassis_yaw,
            "chassis_omega": chassis_omega,
            "chassis_roll": c_roll,
            "chassis_pitch": c_pitch,
            "chassis_x": chassis_x,
            "chassis_y": chassis_y,
            "chassis_vx_world": chassis_vx_world,
            "chassis_vy_world": chassis_vy_world,
            "wheel_omega": wheel_omega,
            "big_world_yaw": b_yaw,
            "big_world_yaw_rate": big_world_yaw_rate,
            "small_world_yaw": g_yaw,
            "small_world_yaw_rate": small_world_yaw_rate,
            "small_rel_yaw": syaw_rel,
            "small_rel_yaw_rate": syaw_vel,
            "app_pitch": app_pitch,
            "app_pitch_rate": app_gyro_y,
            "pit_rel": pit_rel,
            "fold_pos": fold_pos,
            "fold_vel": fold_vel,
            "mimic_err": mimic_err,
        }

    def reset(self, data, initial_small_yaw_rad: float = 0.0) -> GimbalTelemetry:
        """Reset robot to normal unfolded pose and initialize patrol planner."""
        self.mj.mj_resetDataKeyframe(self.model, data, 0)
        data.qpos[self.model.jnt_qposadr[self.j_small_yaw]] = initial_small_yaw_rad
        data.qvel[:] = 0.0
        data.ctrl[:] = 0.0
        self.mj.mj_forward(self.model, data)

        self.pid_pit_angle.reset()
        self.pid_pit_omega.reset()
        self.disturbance.reset()
        self._last_pit_pos_speed = 0.0
        self._pit_ref_primed = False
        self.motion.reset()
        self.contact.clear(data)
        self._freeze_patrol = False
        self._last_ref = None
        self.rotor_transitioning = False
        self.rotor_transition_progress = 0.0

        s = self._read_sensors(data)
        ref = self.planner.reset(
            big_world_yaw_rad=s["big_world_yaw"],
            small_world_yaw_rad=s["small_world_yaw"],
            small_rel_yaw_rad=s["small_rel_yaw"],
        )
        self.last_telemetry = self._make_telemetry(data.time, ref, s, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, ref.world_pitch_rad)
        return self.last_telemetry

    def set_move_command(self, vx_world_mps: float, vy_world_mps: float) -> None:
        """World-frame operator command consumed (and slew-rate-limited) each step."""
        self.motion.set_target_world(vx_world_mps, vy_world_mps)

    def set_freeze_patrol(self, freeze: bool) -> None:
        self._freeze_patrol = bool(freeze)

    def set_rotor_transition(self, transitioning: bool, progress: float = 0.0) -> None:
        self.rotor_transitioning = bool(transitioning)
        self.rotor_transition_progress = float(progress)

    def _drive_chassis(
        self,
        data,
        control_dt: float,
        chassis_spin_rad_s: float,
        cmd_vx_world_mps: float,
        cmd_vy_world_mps: float,
        chassis_yaw_rad: float,
        wheel_omega: tuple[float, float, float, float],
    ) -> tuple[ChassisMotionState, float, float, float]:
        """Torque-level Omni control + analytic ground contact (Omni.hpp core)."""
        p = self.cfg.chassis_motion
        self.motion.set_target_world(cmd_vx_world_mps, cmd_vy_world_mps)
        self.motion.update_command(control_dt)
        vx_body, vy_body = rotate_world_to_body(
            self.motion.cmd_vx_world_mps, self.motion.cmd_vy_world_mps, chassis_yaw_rad
        )
        max_v = p.max_linear_speed_mps
        ratio = 0.0 if max_v <= 1e-6 else min(1.0, math.hypot(vx_body, vy_body) / max_v)
        # Firmware UpdateCMD: scale rotor speed down as translation grows.
        wz_cmd = chassis_spin_rad_s * (1.0 - (1.0 - p.rotor_speed_scale) * ratio)
        state = self.motion.step(
            control_dt, vx_body, vy_body, wz_cmd, wheel_omega,
            data.xmat[self.bid_chassis].reshape(3, 3),
        )
        for act_id, tau in zip(self.act_wheels, state.torque_nm):
            data.ctrl[act_id] = float(tau)
        self.contact.apply(data)
        return state, vx_body, vy_body, wz_cmd

    def step_dynamics(
        self,
        data,
        control_dt: float,
        chassis_spin_rad_s: float = 0.0,
        cmd_vx_world_mps: float = 0.0,
        cmd_vy_world_mps: float = 0.0,
    ) -> GimbalTelemetry:
        """Run one 1 kHz firmware control update and apply motor torques to MuJoCo."""
        s = self._read_sensors(data)
        if self._freeze_patrol and self._last_ref is not None:
            ref = self._last_ref
        else:
            ref = self.planner.step(control_dt)
            self._last_ref = ref

        # 1. Dual-yaw inertial coupling feedforward estimator (Gimbal.hpp:1838-1877)
        tau_coupling_injected = self.disturbance.update(
            s["big_world_yaw_rate"], s["small_rel_yaw"], control_dt
        )
        tau_coupling_cand = self.disturbance.candidate_nm

        # 2. Big Yaw SMC in world frame (Gimbal.hpp:923-936)
        tau_big_yaw = self.big_yaw_smc.calculate(
            ref_theta=ref.big_world_yaw_rad,
            ref_omega=ref.big_world_yaw_rate_rad_s,
            ref_alpha=0.0,
            fb_theta=s["big_world_yaw"],
            fb_omega=s["big_world_yaw_rate"],
            j_kg_m2=self.cfg.j_yaw_cad,
        )

        # 3. Small Yaw SMC in world frame using production sentry.yaml gains (Gimbal.hpp:2011-2029)
        tau_small_yaw = self.small_yaw_smc.calculate(
            ref_theta=ref.small_world_yaw_rad,
            ref_omega=ref.small_world_yaw_rate_rad_s,
            ref_alpha=0.0,
            fb_theta=s["small_world_yaw"],
            fb_omega=s["small_world_yaw_rate"],
            j_kg_m2=self.cfg.j_syaw,
            extra_torque_nm=tau_coupling_injected,
        )

        # 4. Pitch cascade PID + gravity/inertia feedforward (Gimbal.hpp:868-870, 1969-1995)
        target_pit = ref.world_pitch_rad
        if self.cfg.apply_firmware_pitch_limit:
            target_pit = apply_pitch_limit(
                target_pit,
                s["app_pitch"],
                s["pit_rel"],
                self.cfg.pitch_max_rad,
                self.cfg.pitch_min_rad,
                1.0,
            )

        pit_pos_speed = self.pid_pit_angle.calculate(
            target_pit, s["app_pitch"], control_dt, fb_dot=s["app_pitch_rate"]
        )
        # Only feed forward reference velocity/accel when not clipped by pitch limit
        unclipped = abs(target_pit - ref.world_pitch_rad) < 1e-6
        pit_speed_ref = pit_pos_speed + (ref.world_pitch_rate_rad_s if unclipped else 0.0)
        pit_pos_accel = (
            (pit_pos_speed - self._last_pit_pos_speed) / control_dt if self._pit_ref_primed else 0.0
        )
        # Clamp differentiated outer-loop derivative to prevent step-change spikes
        pit_pos_accel = max(-40.0, min(40.0, pit_pos_accel))
        self._last_pit_pos_speed = pit_pos_speed
        self._pit_ref_primed = True
        pit_accel_ref = pit_pos_accel + (ref.world_pitch_accel_rad_s2 if unclipped else 0.0)
        grav_comp_nm = (
            self.cfg.pit_grav_cos_nm * math.cos(s["app_pitch"])
            - self.cfg.pit_grav_sin_nm * math.sin(s["app_pitch"])
        )
        self.pid_pit_omega.set_feedforward(self.cfg.j_pit * pit_accel_ref + grav_comp_nm)
        tau_pitch_app = self.pid_pit_omega.calculate(pit_speed_ref, s["app_pitch_rate"], control_dt)

        # 5. Folding linkage hold at normal unfolded position (-1.6 rad)
        tau_fold = self.cfg.fold_kp * (self.cfg.fold_target_rad - s["fold_pos"]) - self.cfg.fold_kd * s["fold_vel"]
        tau_fold = max(-self.cfg.fold_torque_limit_nm, min(self.cfg.fold_torque_limit_nm, tau_fold))

        # Apply actuator commands to MuJoCo
        motion_state, _, _, _ = self._drive_chassis(
            data,
            control_dt,
            chassis_spin_rad_s,
            cmd_vx_world_mps,
            cmd_vy_world_mps,
            s["chassis_yaw"],
            s["wheel_omega"],
        )
        data.ctrl[self.act_big_yaw] = tau_big_yaw
        data.ctrl[self.act_small_yaw] = tau_small_yaw
        data.ctrl[self.act_fold] = tau_fold
        # yaw_joint5 axis is +Y (nose DOWN), while app_pitch is nose UP -> negate!
        data.ctrl[self.act_pitch] = -tau_pitch_app

        self.last_telemetry = self._make_telemetry(
            data.time,
            ref,
            s,
            tau_big_yaw,
            tau_small_yaw,
            tau_pitch_app,
            tau_fold,
            tau_coupling_cand,
            tau_coupling_injected,
            target_pit,
            motion_state=motion_state,
            slip=tuple(self.contact.last_slip),
        )
        return self.last_telemetry

    def step_kinematic(
        self,
        data,
        dt: float,
        chassis_spin_rad_s: float = 0.0,
        cmd_vx_world_mps: float = 0.0,
        cmd_vy_world_mps: float = 0.0,
    ) -> GimbalTelemetry:
        """Pure ideal firmware reference playback (sets MuJoCo joints directly via mj_forward)."""
        if self._freeze_patrol and self._last_ref is not None:
            ref = self._last_ref
        else:
            ref = self.planner.step(dt)
            self._last_ref = ref

        p = self.cfg.chassis_motion
        free_qadr = int(self.model.jnt_qposadr[self.j_chassis_free])
        free_dadr = int(self.model.jnt_dofadr[self.j_chassis_free])
        yaw = float(quat_to_zyx_euler(data.qpos[free_qadr + 3 : free_qadr + 7])[2])

        self.motion.set_target_world(cmd_vx_world_mps, cmd_vy_world_mps)
        self.motion.update_command(dt)
        vx_world = self.motion.cmd_vx_world_mps
        vy_world = self.motion.cmd_vy_world_mps
        vx_body, vy_body = rotate_world_to_body(vx_world, vy_world, yaw)
        max_v = p.max_linear_speed_mps
        ratio = 0.0 if max_v <= 1e-6 else min(1.0, math.hypot(vx_body, vy_body) / max_v)
        wz = chassis_spin_rad_s * (1.0 - (1.0 - p.rotor_speed_scale) * ratio)
        omega_sp = inverse_kinematics(
            vx_body, vy_body, wz, p.wheel_radius_m, p.wheel_to_center_m
        )

        x = float(data.qpos[free_qadr]) + vx_world * dt
        y = float(data.qpos[free_qadr + 1]) + vy_world * dt
        z = float(data.qpos[free_qadr + 2])
        yaw_new = yaw + wz * dt
        data.qpos[free_qadr : free_qadr + 7] = (
            x,
            y,
            z,
            math.cos(0.5 * yaw_new),
            0.0,
            0.0,
            math.sin(0.5 * yaw_new),
        )
        data.qvel[free_dadr : free_dadr + 6] = (vx_world, vy_world, 0.0, 0.0, 0.0, wz)
        for i, qadr in enumerate(self.wheel_qpos):
            data.qpos[qadr] += omega_sp[i] * dt

        # World heading = chassis_yaw + (q_big_yaw - pi/4)
        q_big_yaw = (ref.big_world_yaw_rad - yaw_new) + math.pi / 4.0
        target_pit = ref.world_pitch_rad
        if self.cfg.apply_firmware_pitch_limit:
            target_pit = max(self.cfg.pitch_min_rad, min(self.cfg.pitch_max_rad, target_pit))

        data.qpos[self.model.jnt_qposadr[self.j_big_yaw]] = q_big_yaw
        data.qvel[self.model.jnt_dofadr[self.j_big_yaw]] = ref.big_world_yaw_rate_rad_s - wz
        data.qpos[self.model.jnt_qposadr[self.j_small_yaw]] = ref.small_rel_yaw_rad
        data.qvel[self.model.jnt_dofadr[self.j_small_yaw]] = ref.small_rel_yaw_rate_rad_s
        data.qpos[self.model.jnt_qposadr[self.j_fold]] = self.cfg.fold_target_rad
        data.qpos[self.model.jnt_qposadr[self.j_mimic3]] = self.cfg.fold_target_rad
        data.qpos[self.model.jnt_qposadr[self.j_mimic4]] = self.cfg.fold_target_rad
        data.qpos[self.model.jnt_qposadr[self.j_pitch]] = -self.cfg.fold_target_rad - target_pit
        data.qvel[self.model.jnt_dofadr[self.j_pitch]] = -ref.world_pitch_rate_rad_s
        data.time += dt
        self.mj.mj_forward(self.model, data)

        s = self._read_sensors(data)
        motion_state = ChassisMotionState(
            torque_nm=(0.0, 0.0, 0.0, 0.0),
            omega_setpoint_rad_s=omega_sp,
            wheel_omega_rad_s=omega_sp,
            force_n=(0.0, 0.0, 0.0, 0.0),
            measured_vx_mps=vx_body,
            measured_vy_mps=vy_body,
            measured_wz_rad_s=wz,
            cmd_vx_world_mps=vx_world,
            cmd_vy_world_mps=vy_world,
            cmd_vx_body_mps=vx_body,
            cmd_vy_body_mps=vy_body,
            cmd_wz_rad_s=wz,
            force_saturated=False,
            torque_saturated=False,
            wheel_speed_saturated=False,
            power_w=0.0,
        )
        self.last_telemetry = self._make_telemetry(
            data.time,
            ref,
            s,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            target_pit,
            motion_state=motion_state,
            slip=(0.0, 0.0, 0.0, 0.0),
        )
        return self.last_telemetry

    def _make_telemetry(
        self,
        sim_time_s: float,
        ref: PatrolReference,
        s: dict[str, float],
        tau_big: float,
        tau_sm: float,
        tau_pit: float,
        tau_fold: float,
        tau_cpl_cand: float,
        tau_cpl_inj: float,
        target_pit_lim: float,
        motion_state: Optional[ChassisMotionState] = None,
        slip: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0),
    ) -> GimbalTelemetry:
        cmd_vx_world = motion_state.cmd_vx_world_mps if motion_state is not None else 0.0
        cmd_vy_world = motion_state.cmd_vy_world_mps if motion_state is not None else 0.0
        speed_error = math.hypot(
            s["chassis_vx_world"] - cmd_vx_world,
            s["chassis_vy_world"] - cmd_vy_world,
        )
        return GimbalTelemetry(
            sim_time_s=sim_time_s,
            ref=ref,
            chassis_yaw_rad=wrap_pm_pi(s["chassis_yaw"]),
            chassis_omega_rad_s=s["chassis_omega"],
            big_world_yaw_rad=wrap_pm_pi(s["big_world_yaw"]),
            big_world_yaw_rate_rad_s=s["big_world_yaw_rate"],
            small_world_yaw_rad=wrap_pm_pi(s["small_world_yaw"]),
            small_world_yaw_rate_rad_s=s["small_world_yaw_rate"],
            small_rel_yaw_rad=s["small_rel_yaw"],
            small_rel_yaw_rate_rad_s=s["small_rel_yaw_rate"],
            world_pitch_rad=s["app_pitch"],
            world_pitch_rate_rad_s=s["app_pitch_rate"],
            pitch_target_limited_rad=target_pit_lim,
            fold_angle_rad=s["fold_pos"],
            mimic_err_rad=s["mimic_err"],
            tau_big_yaw_nm=tau_big,
            tau_small_yaw_nm=tau_sm,
            tau_pitch_nm=tau_pit,
            tau_fold_nm=tau_fold,
            tau_coupling_candidate_nm=tau_cpl_cand,
            tau_coupling_injected_nm=tau_cpl_inj,
            err_big_yaw_rad=cycle_diff(s["big_world_yaw"], ref.big_world_yaw_rad),
            err_small_world_yaw_rad=cycle_diff(s["small_world_yaw"], ref.small_world_yaw_rad),
            err_small_rel_yaw_rad=s["small_rel_yaw"] - ref.small_rel_yaw_rad,
            err_pitch_rad=s["app_pitch"] - target_pit_lim,
            chassis_x_m=s["chassis_x"],
            chassis_y_m=s["chassis_y"],
            chassis_roll_rad=s["chassis_roll"],
            chassis_pitch_rad=s["chassis_pitch"],
            chassis_vx_world_mps=s["chassis_vx_world"],
            chassis_vy_world_mps=s["chassis_vy_world"],
            chassis_speed_error_mps=speed_error,
            cmd_vx_world_mps=cmd_vx_world,
            cmd_vy_world_mps=cmd_vy_world,
            cmd_vx_body_mps=(
                motion_state.cmd_vx_body_mps if motion_state is not None else 0.0
            ),
            cmd_vy_body_mps=(
                motion_state.cmd_vy_body_mps if motion_state is not None else 0.0
            ),
            cmd_wz_rad_s=(motion_state.cmd_wz_rad_s if motion_state is not None else 0.0),
            wheel_omega_rad_s=s["wheel_omega"],
            wheel_omega_setpoint_rad_s=(
                motion_state.omega_setpoint_rad_s
                if motion_state is not None
                else (0.0, 0.0, 0.0, 0.0)
            ),
            wheel_slip_ratio=slip,
            wheel_torque_nm=(
                motion_state.torque_nm if motion_state is not None else (0.0, 0.0, 0.0, 0.0)
            ),
            force_saturated=(
                motion_state.force_saturated if motion_state is not None else False
            ),
            torque_saturated=(
                motion_state.torque_saturated if motion_state is not None else False
            ),
            wheel_speed_saturated=(
                motion_state.wheel_speed_saturated if motion_state is not None else False
            ),
            power_w=(motion_state.power_w if motion_state is not None else 0.0),
            slope=motion_state.slope if motion_state is not None else SlopeCompensation(enabled=False),
            rotor_transitioning=self.rotor_transitioning,
            rotor_transition_progress=self.rotor_transition_progress,
            freeze_patrol=self._freeze_patrol,
        )

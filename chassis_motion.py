#!/usr/bin/env python3
"""Omni chassis translation for the MuJoCo sentry simulation.

Ports the core of ``PLDX_Template_mc02/Modules/GUET-PLDX/Chassis/Omni.hpp``
(kinematics, force allocation, velocity/omega/wheel-speed loops, limits) and
couples it to an analytic four-point wheel-ground contact model.

Frames / wheel order
--------------------
Chassis frame: +X forward, +Y left, +Z up (MuJoCo navigation frame).
MuJoCo joints ``360_joint1..4`` are [RF, LF, LB, RB]; their CAD centres sit at
45/135/225/315 deg with radial axles, so each rolling direction is tangential
(a standard X-drive omni layout).

The firmware model frame is +X right / +Y forward with wheel order
[LF, LB, RB, RF]; the formulas below are derived directly from the MuJoCo
geometry rather than copied from the C++ wheel indexing, then validated by the
inverse/forward round-trip in ``test_patrol_sim.py``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from slope_terrain import DEFAULT_TERRAIN

SQRT2 = math.sqrt(2.0)
INV_SQRT2 = 1.0 / SQRT2
NUM_WHEELS = 4

WHEEL_JOINT_NAMES = ("360_joint1", "360_joint2", "360_joint3", "360_joint4")
WHEEL_BODY_NAMES = ("RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel")
# MuJoCo hinge axes in the wheel-body frame.
WHEEL_AXIS_LOCAL = (
    np.array([1.0, 0.0, 0.0]),
    np.array([0.0, 1.0, 0.0]),
    np.array([-1.0, 0.0, 0.0]),
    np.array([0.0, -1.0, 0.0]),
)


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------


@dataclass
class ChassisMotionParam:
    """CAD geometry/mass chosen by the user plus firmware-derived control limits."""

    # CAD geometry and mass (Q9/Q15-b/Q16: use the CAD values, not the firmware
    # wheel_radius=0.075 / wheel_to_center=0.245 / mass=28 kg).
    wheel_radius_m: float = 0.06298
    wheel_to_center_m: float = 0.24189809
    mass_kg: float = 17.74711361
    yaw_inertia_kg_m2: float = 0.50

    # Firmware navigation limits. ff_max_* <= 0 means auto / disabled, matching
    # Omni.hpp: 0 -> sqrt(2)*m*a and Iz*alpha; negative -> disabled.
    max_acceleration_mps2: float = 2.0
    max_angular_acceleration_rad_s2: float = 4.0
    ff_max_force_n: float = 0.0
    ff_max_torque_nm: float = 0.0

    # M3508 output-side limits (Omni.hpp OMNI_MOTOR_MAX_OMEGA = 52 rad/s).
    wheel_torque_limit_nm: float = 4.93
    wheel_speed_limit_rad_s: float = 52.0
    wheel_derate_start_rad_s: float = 45.0

    # Firmware control law (sentry.yaml: pid_velocity p=14, pid_omega p=30,
    # pid_wheel_speed p=1; rotor_speed_scale=0.80).
    rotor_speed_scale: float = 0.80
    pid_velocity_p: float = 14.0
    pid_omega_p: float = 30.0
    pid_wheel_p: float = 1.0
    wheel_resistance_nm: float = 0.0

    # Operator command shaping (Q11; 6 m/s^2 is deliberately a stress command).
    base_speed_mps: float = 1.5
    sprint_speed_mps: float = 3.0
    cmd_accel_mps2: float = 6.0
    cmd_decel_mps2: float = 8.0

    # Analytic wheel-ground contact defaults (Q19).
    mu_long: float = 0.9
    mu_lat: float = 0.05
    contact_k_n_per_m: float = 10000.0
    contact_c_n_s_per_m: float = 200.0
    slip_eps_mps: float = 0.01
    rolling_resistance_nm: float = 0.01

    # ---- derived ---------------------------------------------------------
    @property
    def max_linear_speed_mps(self) -> float:
        return self.wheel_radius_m * self.wheel_speed_limit_rad_s

    @property
    def max_yaw_rate_rad_s(self) -> float:
        if self.wheel_to_center_m <= 1e-9:
            return 0.0
        return self.max_linear_speed_mps / self.wheel_to_center_m

    def effective_ff_max_force_n(self) -> float:
        if self.ff_max_force_n < 0.0:
            return 0.0
        if self.ff_max_force_n > 0.0:
            return self.ff_max_force_n
        return SQRT2 * self.mass_kg * self.max_acceleration_mps2

    def effective_ff_max_torque_nm(self) -> float:
        if self.ff_max_torque_nm < 0.0:
            return 0.0
        if self.ff_max_torque_nm > 0.0:
            return self.ff_max_torque_nm
        return self.yaw_inertia_kg_m2 * self.max_angular_acceleration_rad_s2


# ---------------------------------------------------------------------------
# Kinematics (derived from the MuJoCo wheel axes, then round-trip tested)
# ---------------------------------------------------------------------------


def inverse_kinematics(
    vx_mps: float, vy_mps: float, wz_rad_s: float, radius_m: float, to_center_m: float
) -> tuple[float, float, float, float]:
    """Body twist -> wheel angular speeds [RF, LF, LB, RB], rad/s.

    No-slip condition: (v + wz*d*t_i).t_i + omega_i*r = 0, with
    t_i = (-sin(phi_i), cos(phi_i)) the tangential rolling direction.
    """
    r = radius_m
    d = to_center_m
    return (
        -(INV_SQRT2 * vx_mps + INV_SQRT2 * vy_mps + wz_rad_s * d) / r,   # RF
        -(-INV_SQRT2 * vx_mps + INV_SQRT2 * vy_mps + wz_rad_s * d) / r,  # LF
        -(-INV_SQRT2 * vx_mps - INV_SQRT2 * vy_mps + wz_rad_s * d) / r,  # LB
        -(INV_SQRT2 * vx_mps - INV_SQRT2 * vy_mps + wz_rad_s * d) / r,   # RB
    )


def forward_kinematics(
    omega: tuple[float, float, float, float], radius_m: float, to_center_m: float
) -> tuple[float, float, float]:
    """Wheel angular speeds [RF, LF, LB, RB] -> body twist (vx, vy, wz)."""
    w0, w1, w2, w3 = omega
    r = radius_m
    d = to_center_m
    vx = -(w0 - w1 - w2 + w3) * r / (2.0 * SQRT2)
    vy = -(w0 + w1 - w2 - w3) * r / (2.0 * SQRT2)
    wz = -(w0 + w1 + w2 + w3) * r / (4.0 * d)
    return vx, vy, wz


def allocate_force(
    fx_n: float, fy_n: float, mz_nm: float, to_center_m: float
) -> tuple[float, float, float, float]:
    """Body wrench -> per-wheel longitudinal forces [RF, LF, LB, RB], N.

    Forces act along each wheel's tangential rolling direction; Mz = d*sum(f).
    """
    fz = mz_nm / to_center_m
    c = 0.5 * INV_SQRT2
    q = 0.25 * fz
    return (
        c * (fx_n + fy_n) + q,    # RF
        c * (-fx_n + fy_n) + q,   # LF
        c * (-fx_n - fy_n) + q,   # LB
        c * (fx_n - fy_n) + q,    # RB
    )


def rotate_world_to_body(
    vx_world: float, vy_world: float, yaw_rad: float
) -> tuple[float, float]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return c * vx_world + s * vy_world, -s * vx_world + c * vy_world


def rotate_body_to_world(
    vx_body: float, vy_body: float, yaw_rad: float
) -> tuple[float, float]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return c * vx_body - s * vy_body, s * vx_body + c * vy_body


# ---------------------------------------------------------------------------
# Simple P loop (the firmware's velocity/omega/wheel loops are all p-only here)
# ---------------------------------------------------------------------------


class _PidP:
    def __init__(self, p: float) -> None:
        self.p = float(p)
        self.last_out = 0.0

    def reset(self) -> None:
        self.last_out = 0.0

    def calculate(self, sp: float, fb: float, dt: float) -> float:
        if not (math.isfinite(sp) and math.isfinite(fb) and math.isfinite(dt) and dt > 0.0):
            return self.last_out
        out = self.p * (sp - fb)
        self.last_out = out
        return out


@dataclass(frozen=True)
class SlopeCompensation:
    enabled: bool = True
    tilt_rad: float = 0.0
    gain: float = 0.0
    gravity_body_n: tuple = (0.0, 0.0)
    force_body_n: tuple = (0.0, 0.0)
    wheel_force_n: tuple = (0.0, 0.0, 0.0, 0.0)
    wheel_torque_nm: tuple = (0.0, 0.0, 0.0, 0.0)


def slope_compensation(rotation_wb, param, enabled=True):
    """Omni::FeedForward projection + shared smoothstep; actual chassis attitude.

    CAD wheel positive spin moves the body opposite its rolling tangent, hence
    applied motor torque is -radius * allocated ground force (virtual work).
    """
    up = np.asarray(rotation_wb).reshape(3, 3).T @ np.array([0., 0., 1.])
    if not np.all(np.isfinite(up)) or not math.isfinite(param.mass_kg) or param.mass_kg <= 0:
        return SlopeCompensation(enabled=enabled)
    sine = float(np.linalg.norm(up[:2]))
    u = min(1., max(0., sine / math.sin(math.pi / 50)))
    gain = u*u*(3-2*u)
    gravity = -param.mass_kg * 9.81 * up[:2]
    force = -gravity * gain if enabled else np.zeros(2)
    wheels = allocate_force(*force, 0., param.wheel_to_center_m)
    return SlopeCompensation(enabled, math.acos(float(np.clip(up[2], -1., 1.))),
                             gain, tuple(gravity), tuple(force), wheels,
                             tuple(-f*param.wheel_radius_m for f in wheels))


# ---------------------------------------------------------------------------
# Torque-level Omni controller
# ---------------------------------------------------------------------------


@dataclass
class ChassisMotionState:
    torque_nm: tuple[float, float, float, float]
    omega_setpoint_rad_s: tuple[float, float, float, float]
    wheel_omega_rad_s: tuple[float, float, float, float]
    force_n: tuple[float, float, float, float]
    measured_vx_mps: float
    measured_vy_mps: float
    measured_wz_rad_s: float
    cmd_vx_world_mps: float
    cmd_vy_world_mps: float
    cmd_vx_body_mps: float
    cmd_vy_body_mps: float
    cmd_wz_rad_s: float
    force_saturated: bool
    torque_saturated: bool
    wheel_speed_saturated: bool
    power_w: float
    slope: SlopeCompensation = SlopeCompensation()


class ChassisMotionController:
    """Torque-level port of the Omni navigation/rotor control chain."""

    def __init__(self, param: ChassisMotionParam) -> None:
        self.p = param
        self.slope_enabled = True
        self.pid_vx = _PidP(param.pid_velocity_p)
        self.pid_vy = _PidP(param.pid_velocity_p)
        self.pid_omega = _PidP(param.pid_omega_p)
        self.pid_wheel = [_PidP(param.pid_wheel_p) for _ in range(NUM_WHEELS)]

        self.cmd_vx_world_mps = 0.0
        self.cmd_vy_world_mps = 0.0
        self._target_vx_world_mps = 0.0
        self._target_vy_world_mps = 0.0

    def reset(self) -> None:
        self.pid_vx.reset()
        self.pid_vy.reset()
        self.pid_omega.reset()
        for pid in self.pid_wheel:
            pid.reset()
        self.cmd_vx_world_mps = 0.0
        self.cmd_vy_world_mps = 0.0
        self._target_vx_world_mps = 0.0
        self._target_vy_world_mps = 0.0

    def set_target_world(self, vx_world_mps: float, vy_world_mps: float) -> None:
        self._target_vx_world_mps = float(vx_world_mps)
        self._target_vy_world_mps = float(vy_world_mps)

    def update_command(self, dt_s: float) -> None:
        """Ramp the world-frame operator command (Q11: 6 / 8 m/s^2)."""
        if not (math.isfinite(dt_s) and dt_s > 0.0):
            return
        tx = self._target_vx_world_mps
        ty = self._target_vy_world_mps
        dx = tx - self.cmd_vx_world_mps
        dy = ty - self.cmd_vy_world_mps
        dist = math.hypot(dx, dy)
        if dist <= 1e-12:
            return
        cur_mag = math.hypot(self.cmd_vx_world_mps, self.cmd_vy_world_mps)
        tgt_mag = math.hypot(tx, ty)
        speeding_up = (tx * self.cmd_vx_world_mps + ty * self.cmd_vy_world_mps) >= 0.0 and (
            tgt_mag >= cur_mag
        )
        limit = (
            self.p.cmd_accel_mps2 if speeding_up else self.p.cmd_decel_mps2
        ) * dt_s
        if dist > limit:
            scale = limit / dist
            self.cmd_vx_world_mps += dx * scale
            self.cmd_vy_world_mps += dy * scale
        else:
            self.cmd_vx_world_mps = tx
            self.cmd_vy_world_mps = ty

    def step(
        self,
        dt_s: float,
        cmd_vx_body_mps: float,
        cmd_vy_body_mps: float,
        cmd_wz_rad_s: float,
        wheel_omega_rad_s: tuple[float, float, float, float],
        rotation_wb=None,
    ) -> ChassisMotionState:
        p = self.p
        r = p.wheel_radius_m
        d = p.wheel_to_center_m

        meas_vx, meas_vy, meas_wz = forward_kinematics(wheel_omega_rad_s, r, d)

        fx = self.pid_vx.calculate(cmd_vx_body_mps, meas_vx, dt_s)
        fy = self.pid_vy.calculate(cmd_vy_body_mps, meas_vy, dt_s)
        mz = self.pid_omega.calculate(cmd_wz_rad_s, meas_wz, dt_s)

        force_saturated = False
        f_max = p.effective_ff_max_force_n()
        f_norm = math.hypot(fx, fy)
        if f_max > 0.0 and f_norm > f_max:
            scale = f_max / f_norm
            fx *= scale
            fy *= scale
            force_saturated = True
        torque_saturated = False
        t_max = p.effective_ff_max_torque_nm()
        if t_max > 0.0 and abs(mz) > t_max:
            mz = math.copysign(t_max, mz)
            torque_saturated = True

        force = allocate_force(fx, fy, mz, d)
        omega_sp = inverse_kinematics(cmd_vx_body_mps, cmd_vy_body_mps, cmd_wz_rad_s, r, d)

        slope = slope_compensation(np.eye(3) if rotation_wb is None else rotation_wb,
                                   p, self.slope_enabled)
        torques = []
        wheel_speed_saturated = False
        for i in range(NUM_WHEELS):
            speed_pid = self.pid_wheel[i].calculate(omega_sp[i], wheel_omega_rad_s[i], dt_s)
            tau = force[i] * r + speed_pid + p.wheel_resistance_nm + slope.wheel_torque_nm[i]
            tau = max(-p.wheel_torque_limit_nm, min(p.wheel_torque_limit_nm, tau))

            w = wheel_omega_rad_s[i]
            aw = abs(w)
            if aw > p.wheel_derate_start_rad_s:
                span = max(p.wheel_speed_limit_rad_s - p.wheel_derate_start_rad_s, 1e-6)
                derate = max(0.0, (p.wheel_speed_limit_rad_s - aw) / span)
                tau *= derate
            if aw > p.wheel_speed_limit_rad_s:
                # Soft overspeed brake; the torque-speed envelope is a limitation.
                tau -= 2.0 * (aw - p.wheel_speed_limit_rad_s) * math.copysign(1.0, w)
                tau = max(-p.wheel_torque_limit_nm, min(p.wheel_torque_limit_nm, tau))
                wheel_speed_saturated = True
            if aw >= p.wheel_speed_limit_rad_s - 0.5:
                wheel_speed_saturated = True
            torques.append(tau)

        power_w = sum(abs(torques[i] * wheel_omega_rad_s[i]) for i in range(NUM_WHEELS))

        return ChassisMotionState(
            torque_nm=tuple(torques),
            omega_setpoint_rad_s=omega_sp,
            wheel_omega_rad_s=tuple(wheel_omega_rad_s),
            force_n=force,
            measured_vx_mps=meas_vx,
            measured_vy_mps=meas_vy,
            measured_wz_rad_s=meas_wz,
            cmd_vx_world_mps=self.cmd_vx_world_mps,
            cmd_vy_world_mps=self.cmd_vy_world_mps,
            cmd_vx_body_mps=cmd_vx_body_mps,
            cmd_vy_body_mps=cmd_vy_body_mps,
            cmd_wz_rad_s=cmd_wz_rad_s,
            force_saturated=force_saturated,
            torque_saturated=torque_saturated,
            wheel_speed_saturated=wheel_speed_saturated,
            power_w=power_w,
            slope=slope,
        )


# ---------------------------------------------------------------------------
# Analytic four-point wheel-ground contact
# ---------------------------------------------------------------------------


def _cross3(a, b):
    """Fixed 3-vector cross product, avoiding NumPy's generic axis handling."""
    return np.array((a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]))


class GroundContactModel:
    """Applies normal spring-damper + anisotropic Coulomb friction at four points.

    No collision geoms/contacts are used; forces are written to
    ``data.qfrc_applied`` (chassis force via the contact-point Jacobian, wheel
    spin via r * F_long).  This gives slip, body roll/pitch and tipping without
    tuning MuJoCo contact parameters, and models the omni rollers with a much
    smaller lateral friction coefficient.
    """

    MAX_CONTACT_TIMESTEP_S = 0.0001  # Converged for slip_eps=0.01 m/s.

    def __init__(self, model, param: ChassisMotionParam, chassis_body_id: int) -> None:
        import mujoco  # local import keeps the module importable without MuJoCo

        self.mj = mujoco
        self.model = model
        self.p = param
        self.terrain = DEFAULT_TERRAIN
        self.chassis_body = int(chassis_body_id)
        self.wheel_bodies = [
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
            for name in WHEEL_BODY_NAMES
        ]
        self.wheel_dof = [
            int(model.jnt_dofadr[
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            ])
            for name in WHEEL_JOINT_NAMES
        ]
        from contact_kernel import load_kernel
        self._kernel = load_kernel()
        self._kernel_bodies = np.asarray(self.wheel_bodies, dtype=np.int32)
        self._kernel_dofs = np.asarray(self.wheel_dof, dtype=np.int32)
        self._kernel_params = np.zeros(15)
        self._kernel_output = np.zeros(22)
        self.jacp = np.zeros((3, model.nv))
        self.last_slip = [0.0] * NUM_WHEELS
        self.last_normal = [0.0] * NUM_WHEELS
        self.last_long_force = [0.0] * NUM_WHEELS

    def clear(self, data) -> None:
        data.qfrc_applied[:] = 0.0
        data.xfrc_applied[:] = 0.0
        self.last_slip = [0.0] * NUM_WHEELS
        self.last_normal = [0.0] * NUM_WHEELS
        self.last_long_force = [0.0] * NUM_WHEELS

    def advance(self, data, duration_s: float) -> None:
        """Advance physics with fresh contact each <=0.1 ms; motor commands held.

        Only the contact solver is substepped. The caller updates controller,
        command shaping and planner once per 1 ms, exactly as before.
        """
        step_s = min(float(self.model.opt.timestep), self.MAX_CONTACT_TIMESTEP_S)
        steps = round(duration_s / step_s)
        if steps < 1 or not math.isclose(steps * step_s, duration_s, abs_tol=1e-12):
            raise ValueError('Physics timestep must divide the control interval')
        self.model.opt.timestep = step_s
        for _ in range(steps):
            self.apply(data)
            self.mj.mj_step(self.model, data)

    def apply(self, data) -> None:
        if self._kernel is None:
            self._apply_python(data)
            return
        p, t = self.p, self.terrain
        self._kernel_params[:] = (
            p.wheel_radius_m, p.mu_long, p.mu_lat, p.contact_k_n_per_m,
            p.contact_c_n_s_per_m, p.slip_eps_mps, p.rolling_resistance_nm,
            t.start_x, t.center_y, t.width, t.gentle_length, t.main_length,
            t.platform_length, math.tan(math.radians(t.gentle_deg)),
            math.tan(math.radians(t.main_deg)),
        )
        out = self._kernel_output
        self._kernel(data.xmat, data.xpos, data.xipos, data.subtree_com, data.cvel, data.qvel,
                     self._kernel_bodies, self._kernel_dofs, self.chassis_body,
                     self._kernel_params, out)
        data.qfrc_applied[:] = 0.
        # All four forces act on one rigid chassis: sum the wrench before
        # mapping it to generalized forces (equivalent to four Jacobians).
        self.mj.mj_applyFT(self.model, data, out[:3], out[3:6],
                           data.xipos[self.chassis_body], self.chassis_body,
                           data.qfrc_applied)
        data.qfrc_applied[self.wheel_dof] += out[6:10]
        self.last_slip = out[10:14].tolist()
        self.last_normal = out[14:18].tolist()
        self.last_long_force = out[18:22].tolist()

    def _apply_python(self, data) -> None:
        m = self.model
        p = self.p
        data.qfrc_applied[:] = 0.0

        bid = self.chassis_body
        p_com = data.xipos[bid]
        cvel = data.cvel[bid]
        omega_c = cvel[:3]
        v_com = cvel[3:]

        r = p.wheel_radius_m

        for i, wb in enumerate(self.wheel_bodies):
            rot = data.xmat[wb].reshape(3, 3)
            axis = rot @ WHEEL_AXIS_LOCAL[i]
            norm = math.sqrt(float(np.dot(axis, axis)))
            if norm < 1e-9:
                continue
            axis /= norm

            p_wheel = data.xpos[wb]
            height, surface_normal = self.terrain.surface(*p_wheel[:2])
            g = -surface_normal

            # Downward direction perpendicular to the axle (the cylinder's
            # lowest contact direction).  For a horizontal axle this is -Z.
            down = g - np.dot(g, axis) * axis
            dn = math.sqrt(float(np.dot(down, down)))
            if dn < 1e-9:
                down = np.array([0.0, 0.0, -1.0])
            else:
                down /= dn

            t_roll = _cross3(axis, -surface_normal)
            tn = math.sqrt(float(np.dot(t_roll, t_roll)))
            if tn < 1e-9:
                continue
            t_roll /= tn
            t_lat = _cross3(-surface_normal, t_roll)  # along the axle (roller slip direction)

            contact = p_wheel + r * down

            # Velocity of the chassis material at the contact point.
            # MuJoCo cvel uses the root subtree COM as its reference point.
            v_pt = v_com + _cross3(omega_c, contact - data.subtree_com[bid])

            # Wheel surface velocity: chassis translation + spin (omega_w * r * t).
            omega_w = float(data.qvel[self.wheel_dof[i]])
            v_surface = v_pt + omega_w * r * t_roll

            plane_point = np.array([p_wheel[0], p_wheel[1], height])
            penetration = float(np.dot(plane_point - contact, surface_normal))
            if penetration > 0.0:
                v_down = -float(np.dot(v_pt, surface_normal))
                normal = max(
                    0.0,
                    p.contact_k_n_per_m * penetration
                    + p.contact_c_n_s_per_m * v_down,
                )
            else:
                normal = 0.0

            v_long = float(np.dot(v_surface, t_roll))
            v_lat = float(np.dot(v_surface, t_lat))
            eps = p.slip_eps_mps
            f_long = -p.mu_long * normal * math.tanh(v_long / eps)
            f_lat = -p.mu_lat * normal * math.tanh(v_lat / eps)

            force = normal * surface_normal + f_long * t_roll + f_lat * t_lat

            # Chassis generalized force through the point Jacobian.
            self.mj.mj_jac(m, data, self.jacp, None, contact, bid)
            data.qfrc_applied[:] += self.jacp.T @ force

            # Friction reaction torque about the wheel axle + rolling resistance.
            data.qfrc_applied[self.wheel_dof[i]] += r * f_long
            data.qfrc_applied[self.wheel_dof[i]] -= p.rolling_resistance_nm * omega_w

            wheel_surface = omega_w * r
            denom = max(abs(wheel_surface), 0.05)
            self.last_slip[i] = v_long / denom
            self.last_normal[i] = normal
            self.last_long_force[i] = f_long

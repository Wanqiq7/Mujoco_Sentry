#!/usr/bin/env python3
"""Verification tests for the sentry_real MuJoCo patrol model & PLDX controller."""

from __future__ import annotations

import ctypes
from fractions import Fraction
import math
from pathlib import Path
import shutil
import subprocess
import tempfile

import mujoco
import numpy as np

from build_mjcf import DEFAULT_OUTPUT, build_mjcf
from chassis_motion import (
    allocate_force,
    forward_kinematics,
    inverse_kinematics,
)
from chassis_rotor import (
    VariableRotorProfile,
    load_chassis_rotor_config,
)
from patrol_controller import (
    DEFAULT_SENTRY_YAML,
    SentryPatrolController,
    WorldFramePatrolPlanner,
    YawSmc,
    YawSmcParam,
    cycle_diff,
    evaluate_patrol_pitch,
    load_config_from_sentry_yaml,
)

PLDX_ROOT = Path("/home/wanqiq/Sentry/PLDX_Template_mc02")


def test_sentry_yaml_loading():
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    assert math.isclose(cfg.patrol.big_yaw_period_s, 4.0, rel_tol=1e-6)
    assert math.isclose(math.degrees(cfg.patrol.small_yaw_amplitude_rad), 35.0, abs_tol=1e-4)
    assert math.isclose(cfg.patrol.small_yaw_period_s, 1.5, rel_tol=1e-6)
    assert math.isclose(math.degrees(cfg.patrol.pitch_amplitude_rad), 20.0, abs_tol=1e-4)
    assert math.isclose(cfg.patrol.pitch_period_s, 1.15, rel_tol=1e-6)
    assert math.isclose(cfg.patrol.pitch_turn_fraction, 0.2, rel_tol=1e-6)
    assert math.isclose(cfg.syaw_smc.c, 16.572139, rel_tol=1e-6)
    assert math.isclose(cfg.syaw_smc.k, 7.632443, rel_tol=1e-6)
    assert math.isclose(cfg.syaw_smc.epsilon, 6.575385, rel_tol=1e-6)
    assert math.isclose(cfg.syaw_torque_limit_nm, 2.223, rel_tol=1e-6)
    assert math.isclose(cfg.yaw_disturbance.a_kg_m2, 0.00457634931052, rel_tol=1e-9)
    assert math.isclose(cfg.yaw_disturbance.b_kg_m2, -0.00126976799279, rel_tol=1e-9)
    # New mechanical Pitch bounds: -25 deg / +35 deg enclose the ±20 deg sweep.
    assert math.isclose(math.degrees(cfg.pitch_min_rad), -25.0, abs_tol=1e-4)
    assert math.isclose(math.degrees(cfg.pitch_max_rad), 35.0, abs_tol=1e-4)

    # Small-Yaw : Pitch periods are coprime (30:23), not the old 1:1 lock.
    ratio = Fraction(cfg.patrol.small_yaw_period_s).limit_denominator(1000) / Fraction(
        cfg.patrol.pitch_period_s
    ).limit_denominator(1000)
    big_ratio = Fraction(cfg.patrol.big_yaw_period_s).limit_denominator(1000) / Fraction(
        cfg.patrol.pitch_period_s
    ).limit_denominator(1000)
    assert (ratio.numerator, ratio.denominator) == (30, 23), ratio
    assert (big_ratio.numerator, big_ratio.denominator) == (80, 23), big_ratio
    print("[PASS] sentry.yaml parameter extraction matches PLDX production config")
    print(
        f"       Pitch profile: rounded triangle, T={cfg.patrol.pitch_period_s}s, "
        f"turn={cfg.patrol.pitch_turn_fraction}, coprime Ts:Tp=30:23 and Tb:Tp=80:23"
    )


def test_cpp_yaw_smc_parity():
    gpp = shutil.which("g++")
    bridge = PLDX_ROOT / "tools/yaw_coupling_sim/controller_bridge.cpp"
    gimbal_inc = PLDX_ROOT / "Modules/GUET-PLDX/Gimbal"
    libxr_utils = PLDX_ROOT / "Middlewares/Third_Party/LibXR/src/utils"
    libxr_core = PLDX_ROOT / "Middlewares/Third_Party/LibXR/src/core"
    if not (gpp and bridge.exists() and gimbal_inc.exists()):
        print("[SKIP] C++ YawSmc parity test (compiler or bridge missing)")
        return

    with tempfile.TemporaryDirectory() as tmp:
        so_path = Path(tmp) / "libyaw_smc.so"
        cmd = [
            gpp,
            "-std=c++20",
            "-O2",
            "-shared",
            "-fPIC",
            "-DLIBXR_DEFAULT_SCALAR=float",
            f"-I{gimbal_inc}",
            f"-I{libxr_utils}",
            f"-I{libxr_core}",
            str(bridge),
            "-o",
            str(so_path),
        ]
        subprocess.run(cmd, check=True)
        lib = ctypes.CDLL(str(so_path))
        lib.yaw_smc.argtypes = [
            ctypes.POINTER(ctypes.c_double),
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        lib.yaw_smc.restype = ctypes.c_double

        cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
        py_smc = YawSmc(cfg.syaw_smc, cfg.syaw_torque_limit_nm, cyclic=True)
        p = cfg.syaw_smc
        c_vals = (ctypes.c_double * 9)(
            p.c, p.k, p.epsilon, p.q, p.p,
            p.error_deadband_rad, p.ftsmc_switch_rad, p.sat_boundary,
            1.0 if p.ftsmc_enable else 0.0,
        )

        rng = np.random.default_rng(42)
        max_diff = 0.0
        for _ in range(250):
            ref_th = float(rng.uniform(-4.0, 4.0))
            ref_om = float(rng.uniform(-5.0, 5.0))
            ref_al = float(rng.uniform(-10.0, 10.0))
            fb_th = float(rng.uniform(-4.0, 4.0))
            fb_om = float(rng.uniform(-5.0, 5.0))
            extra = float(rng.uniform(-0.5, 0.5))
            c_out = float(
                lib.yaw_smc(c_vals, ref_th, ref_om, ref_al, fb_th, fb_om, cfg.j_syaw, cfg.syaw_torque_limit_nm, extra)
            )
            py_out = py_smc.calculate(ref_th, ref_om, ref_al, fb_th, fb_om, cfg.j_syaw, extra)
            max_diff = max(max_diff, abs(c_out - py_out))
        assert max_diff < 5e-5, f"YawSmc mismatch vs C++: max_diff={max_diff}"
        print(f"[PASS] Python YawSmc matches compiled C++ YawSmc.hpp (max_diff={max_diff:.2e} Nm)")


def test_patrol_kinematic_invariants():
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    planner = WorldFramePatrolPlanner(cfg.patrol)
    ref0 = planner.reset(big_world_yaw_rad=0.0, small_world_yaw_rad=0.0, small_rel_yaw_rad=0.0)

    # Check exact numbers documented in docs/gimbal-world-patrol-plan.md line 42
    assert math.isclose(math.degrees(ref0.big_world_yaw_rate_rad_s), 90.0, abs_tol=1e-4)
    assert math.isclose(math.degrees(ref0.patrol_sweep_rate_rad_s), 148.0459, abs_tol=1e-3)
    assert math.isclose(ref0.forward_time_s, 1.205939, abs_tol=1e-5)
    assert math.isclose(ref0.backward_time_s, 0.294061, abs_tol=1e-5)
    assert math.isclose(ref0.forward_time_s + ref0.backward_time_s, 1.5, abs_tol=1e-9)

    dt = 0.001
    fwd_rates, bwd_rates, rel_angles, pitches, pitch_rates = [], [], [], [], []
    prev_world = ref0.small_world_yaw_rad
    for _ in range(4000):
        r = planner.step(dt)
        dworld = cycle_diff(r.small_world_yaw_rad, prev_world) / dt
        prev_world = r.small_world_yaw_rad
        if r.forward_phase:
            fwd_rates.append(dworld)
        else:
            bwd_rates.append(dworld)
        rel_angles.append(r.small_rel_yaw_rad)
        pitches.append(r.world_pitch_rad)
        pitch_rates.append(r.world_pitch_rate_rad_s)

    # Median avoids the 1-sample corner step at reversal
    med_fwd = float(np.median(fwd_rates))
    med_bwd = float(np.median(bwd_rates))
    assert math.isclose(med_fwd, ref0.patrol_sweep_rate_rad_s, rel_tol=1e-3)
    assert math.isclose(med_bwd, -ref0.patrol_sweep_rate_rad_s, rel_tol=1e-3)
    assert math.isclose(math.degrees(max(rel_angles)), 35.0, abs_tol=0.3)
    assert math.isclose(math.degrees(min(rel_angles)), -35.0, abs_tol=0.3)
    assert math.isclose(math.degrees(max(pitches)), 20.0, abs_tol=0.1)
    assert math.isclose(math.degrees(min(pitches)), -20.0, abs_tol=0.1)

    # Rounded-triangle (trapezoidal-velocity) Pitch profile invariants.
    A = cfg.patrol.pitch_amplitude_rad
    T = cfg.patrol.pitch_period_s
    turn = cfg.patrol.pitch_turn_fraction
    quarter = 0.25 * T
    blend = turn * quarter
    cruise_rate = A / (quarter - 0.5 * blend)
    turn_accel = cruise_rate / blend

    def check(phase_s: float, pos: float, vel: float, acc: float) -> None:
        ref = evaluate_patrol_pitch(phase_s, A, T, turn)
        assert math.isclose(ref.position_rad, pos, abs_tol=1e-9)
        assert math.isclose(ref.velocity_rad_s, vel, abs_tol=1e-9)
        assert math.isclose(ref.acceleration_rad_s2, acc, abs_tol=1e-9)

    check(0.0, 0.0, cruise_rate, 0.0)                 # cruise through zero, no rush
    check(quarter, A, 0.0, -turn_accel)               # parabolic turnaround at +A
    check(2.0 * quarter, 0.0, -cruise_rate, 0.0)      # steady reverse cruise
    check(3.0 * quarter, -A, 0.0, turn_accel)         # turnaround at -A

    cruise_samples = sum(1 for w in pitch_rates if abs(abs(w) - cruise_rate) < 1e-6 * cruise_rate)
    cruise_fraction = cruise_samples / len(pitch_rates)
    assert math.isclose(cruise_fraction, 1.0 - turn, abs_tol=0.02), cruise_fraction
    print(
        f"[PASS] Patrol planner invariants: Vb=+90.0 deg/s, "
        f"Vs_fwd={math.degrees(med_fwd):+.2f} deg/s, Vs_bwd={math.degrees(med_bwd):+.2f} deg/s, "
        f"T_fwd={ref0.forward_time_s:.4f}s / T_bwd={ref0.backward_time_s:.4f}s"
    )
    print(
        f"[PASS] Rounded-triangle Pitch: cruise={math.degrees(cruise_rate):.2f} deg/s "
        f"({100.0 * cruise_fraction:.1f}% of cycle), |turn_accel|={turn_accel:.2f} rad/s^2, "
        f"T={T}s (coprime with Ts={cfg.patrol.small_yaw_period_s}s)"
    )


def run_dynamic_case(model, cfg, chassis_spin: float, duration_s: float = 3.5):
    data = mujoco.MjData(model)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)

    control_dt = 0.001

    n_steps = int(round(duration_s / control_dt))
    records = []
    for _ in range(n_steps):
        tel = ctrl.step_dynamics(data, control_dt, chassis_spin_rad_s=chassis_spin)
        ctrl.contact.advance(data, control_dt)
        if data.time >= 0.4:  # Skip initial startup transient
            records.append(tel)
    return records


def test_mujoco_dynamics():
    xml_path = build_mjcf(output_path=DEFAULT_OUTPUT, use_decimated=True)
    model = mujoco.MjModel.from_xml_path(str(xml_path))

    for spin in (0.0, 4.0, -4.0):
        cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
        recs = run_dynamic_case(model, cfg, chassis_spin=spin, duration_s=3.5)

        big_rate_deg = np.array([math.degrees(r.big_world_yaw_rate_rad_s) for r in recs])
        err_big_deg = np.array([abs(math.degrees(r.err_big_yaw_rad)) for r in recs])
        err_sm_deg = np.array([abs(math.degrees(r.err_small_world_yaw_rad)) for r in recs])
        err_pit_deg = np.array([abs(math.degrees(r.err_pitch_rad)) for r in recs])
        sm_rel_deg = np.array([math.degrees(r.small_rel_yaw_rad) for r in recs])
        pit_deg = np.array([math.degrees(r.world_pitch_rad) for r in recs])
        mimic_err = max(r.mimic_err_rad for r in recs)

        fwd_world = [
            math.degrees(r.small_world_yaw_rate_rad_s)
            for r in recs
            if r.ref.forward_phase and 0.25 < r.ref.yaw_phase_s < r.ref.forward_time_s - 0.05
        ]
        bwd_world = [
            math.degrees(r.small_world_yaw_rate_rad_s)
            for r in recs
            if not r.ref.forward_phase and r.ref.yaw_phase_s > r.ref.forward_time_s + 0.12
        ]
        med_fwd = float(np.median(fwd_world))
        med_bwd = float(np.median(bwd_world))

        assert abs(float(np.mean(big_rate_deg)) - 90.0) < 1.0, f"Big yaw rate off for spin={spin}: {np.mean(big_rate_deg)}"
        assert float(np.mean(err_big_deg)) < 1.0, f"Big yaw mean err too high: {np.mean(err_big_deg)}"
        assert float(np.median(err_sm_deg)) < 1.0, f"Small yaw median err too high: {np.median(err_sm_deg)}"
        assert float(np.mean(err_pit_deg)) < 1.0, f"Pitch err too high: {np.mean(err_pit_deg)}"
        assert mimic_err < 1e-3, f"Linkage mimic error too high: {mimic_err}"
        assert abs(med_fwd - 148.05) < 3.0, f"Forward world sweep speed off: {med_fwd}"
        # During the short 294 ms backward stroke, SMC transiently overshoots velocity
        # (~-174 deg/s) to recover the corner lag from the instantaneous ±296 deg/s step.
        assert -195.0 < med_bwd < -130.0, f"Backward world sweep speed out of band: {med_bwd}"
        assert max(sm_rel_deg) > 33.0 and min(sm_rel_deg) < -33.0
        # Physical overshoot at -35 deg corner stays within sentry.yaml ±40 deg mechanical limit
        assert max(sm_rel_deg) < 40.0 and min(sm_rel_deg) > -40.0, (
            f"Small yaw exceeded ±40 deg mechanical limit: [{min(sm_rel_deg):.2f}, {max(sm_rel_deg):.2f}]"
        )
        assert max(pit_deg) > 19.0 and min(pit_deg) < -19.0

        print(
            f"[PASS] MuJoCo dynamics (chassis_spin={spin:+.1f} rad/s): "
            f"BigYaw={np.mean(big_rate_deg):+.2f} deg/s (err={np.mean(err_big_deg):.2f} deg), "
            f"SmallWorld fwd={med_fwd:+.1f} / bwd={med_bwd:+.1f} deg/s (med err={np.median(err_sm_deg):.2f} deg), "
            f"Pitch=[{min(pit_deg):+.1f}, {max(pit_deg):+.1f}] deg (mean err={np.mean(err_pit_deg):.2f} deg), "
            f"mimic_err={mimic_err:.2e} rad"
        )

    # Firmware mechanical PitchLimit is now -25 deg / +35 deg, which encloses
    # the ±20 deg patrol sweep, so the limiter must pass the waveform unclipped.
    cfg_lim = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    assert math.isclose(math.degrees(cfg_lim.pitch_min_rad), -25.0, abs_tol=1e-4)
    assert math.isclose(math.degrees(cfg_lim.pitch_max_rad), 35.0, abs_tol=1e-4)
    cfg_lim.apply_firmware_pitch_limit = True
    recs_lim = run_dynamic_case(model, cfg_lim, chassis_spin=0.0, duration_s=3.5)
    pit_min = min(math.degrees(r.world_pitch_rad) for r in recs_lim)
    pit_max = max(math.degrees(r.world_pitch_rad) for r in recs_lim)
    assert pit_min < -19.0 and pit_max > 19.0, f"Patrol sweep not fully reached: [{pit_min}, {pit_max}]"
    assert pit_min > -20.5 and pit_max < 20.5, f"Mechanical PitchLimit clipped patrol: [{pit_min}, {pit_max}]"
    print(
        f"[PASS] Firmware PitchLimit (-25/+35 deg) encloses ±20 deg sweep unclipped: "
        f"range=[{pit_min:+.2f}, {pit_max:+.2f}] deg"
    )

    # Test dual-yaw coupling feedforward active
    cfg_cpl = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    cfg_cpl.yaw_disturbance.enabled = True
    recs_cpl = run_dynamic_case(model, cfg_cpl, chassis_spin=3.0, duration_s=2.0)
    max_cpl = max(abs(r.tau_coupling_injected_nm) for r in recs_cpl)
    assert 0.005 < max_cpl < 0.5, f"Unexpected coupling feedforward magnitude: {max_cpl}"
    print(f"[PASS] YawDisturbance inertial coupling FF active: peak |tau_cpl|={max_cpl:.4f} Nm")


def test_omni_kinematics_roundtrip():
    """Inverse -> forward must return the same body twist; the force allocation
    must reconstruct the requested wrench (validates the X-drive signs)."""
    r, d = 0.06298, 0.24189809
    for vx, vy, wz in (
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, -4.0),
        (1.2, -0.7, 3.0),
        (-0.4, 0.3, -6.0),
    ):
        omega = inverse_kinematics(vx, vy, wz, r, d)
        vx2, vy2, wz2 = forward_kinematics(omega, r, d)
        assert math.isclose(vx2, vx, abs_tol=1e-9), (vx, vx2)
        assert math.isclose(vy2, vy, abs_tol=1e-9), (vy, vy2)
        assert math.isclose(wz2, wz, abs_tol=1e-9), (wz, wz2)

    for fx, fy, mz in ((10.0, 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 1.0), (4.0, -3.0, 0.5)):
        f = allocate_force(fx, fy, mz, d)
        # t_i = (-sin(phi), cos(phi)) for RF/LF/LB/RB.
        tx = (1.0 / math.sqrt(2.0), -1.0 / math.sqrt(2.0), -1.0 / math.sqrt(2.0), 1.0 / math.sqrt(2.0))
        ty = (1.0 / math.sqrt(2.0), 1.0 / math.sqrt(2.0), -1.0 / math.sqrt(2.0), -1.0 / math.sqrt(2.0))
        assert math.isclose(sum(f[i] * tx[i] for i in range(4)), fx, abs_tol=1e-9)
        assert math.isclose(sum(f[i] * ty[i] for i in range(4)), fy, abs_tol=1e-9)
        assert math.isclose(d * sum(f), mz, abs_tol=1e-9)
    print("[PASS] Omni X-drive inverse/forward kinematics and force allocation round-trip")


def test_chassis_translation_dynamics():
    """Free chassis + analytic contact + Omni torque control: forward, lateral
    and pure-spin commands must move the chassis in the right direction, keep it
    upright and remain finite.  Thresholds are intentionally loose -- this is a
    baseline/regression guard, not a pass/fail performance verdict (Q22)."""
    xml_path = build_mjcf(output_path=DEFAULT_OUTPUT, use_decimated=True)
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)

    def run(cmd_vx: float, cmd_vy: float, cmd_wz: float, seconds: float = 1.5):
        data = mujoco.MjData(model)
        ctrl = SentryPatrolController(model, cfg)
        ctrl.reset(data)
        tel = ctrl.last_telemetry
        for _ in range(int(seconds / 0.001)):
            tel = ctrl.step_dynamics(
                data,
                0.001,
                chassis_spin_rad_s=cmd_wz,
                cmd_vx_world_mps=cmd_vx,
                cmd_vy_world_mps=cmd_vy,
            )
            ctrl.contact.advance(data, .001)
        return tel

    fwd = run(1.0, 0.0, 0.0)
    assert fwd.chassis_x_m > 0.8, fwd.chassis_x_m
    assert fwd.chassis_vx_world_mps > 0.5, fwd.chassis_vx_world_mps
    assert abs(math.degrees(fwd.chassis_roll_rad)) < 5.0
    assert abs(math.degrees(fwd.chassis_pitch_rad)) < 5.0

    lat = run(0.0, 1.0, 0.0)
    assert lat.chassis_y_m > 0.8, lat.chassis_y_m
    assert lat.chassis_vy_world_mps > 0.5, lat.chassis_vy_world_mps

    spin = run(0.0, 0.0, -4.0)
    assert spin.chassis_omega_rad_s < -3.0, spin.chassis_omega_rad_s

    combined = run(1.0, 0.0, -4.0)
    assert combined.chassis_x_m > 0.8, combined.chassis_x_m
    assert combined.chassis_omega_rad_s < -3.0, combined.chassis_omega_rad_s
    for tel in (fwd, lat, spin, combined):
        for value in (
            tel.chassis_x_m, tel.chassis_y_m, tel.chassis_vx_world_mps,
            tel.chassis_vy_world_mps, tel.chassis_omega_rad_s,
            tel.chassis_roll_rad, tel.chassis_pitch_rad,
        ):
            assert math.isfinite(value), value
    print(
        f"[PASS] Chassis translation/spin: fwd x={fwd.chassis_x_m:+.2f} m "
        f"(vx={fwd.chassis_vx_world_mps:+.2f}), lat y={lat.chassis_y_m:+.2f} m "
        f"(vy={lat.chassis_vy_world_mps:+.2f}), spin wz={spin.chassis_omega_rad_s:+.2f} rad/s, "
        f"combined x={combined.chassis_x_m:+.2f} m / wz={combined.chassis_omega_rad_s:+.2f} rad/s"
    )


def test_variable_rotor_profile():
    rotor_cfg = load_chassis_rotor_config(DEFAULT_SENTRY_YAML)
    vrc = rotor_cfg.variable_rotor
    assert math.isclose(vrc.omega_min_rad_s, 5.0, rel_tol=1e-9)
    assert math.isclose(vrc.omega_max_rad_s, 11.0, rel_tol=1e-9)
    assert math.isclose(vrc.min_step_rad_s, 2.5, rel_tol=1e-9)
    assert math.isclose(vrc.max_accel_rad_s2, 8.0, rel_tol=1e-9)
    assert math.isclose(vrc.dwell_min_s, 0.25, rel_tol=1e-9)
    assert math.isclose(vrc.dwell_max_s, 0.85, rel_tol=1e-9)
    assert vrc.direction < 0.0

    max_rate = rotor_cfg.max_yaw_rate_rad_s
    assert math.isclose(max_rate, 0.075 * 52.0 / 0.245, rel_tol=1e-9)

    dt = 0.001
    duration_s = 20.0

    def run(seed: int):
        profile = VariableRotorProfile()
        profile.reset(0.0, seed, vrc, max_rate)
        rates, targets = [], []
        prev_transitioning = False
        dwell_s = []
        dwell_start = None
        for _ in range(int(duration_s / dt)):
            w = profile.step(dt, vrc, max_rate)
            rates.append(w)
            if profile.transitioning and not prev_transitioning:
                targets.append(profile.target_mag)
                if dwell_start is not None:
                    dwell_s.append(_ * dt - dwell_start)
                dwell_start = None
            if not profile.transitioning and dwell_start is None:
                dwell_start = _ * dt
            prev_transitioning = profile.transitioning
        return np.array(rates), targets, dwell_s

    rates_a, targets, dwell_s = run(seed=12345)
    rates_b, _, _ = run(seed=12345)
    assert np.array_equal(rates_a, rates_b), "Variable rotor is not deterministic for a fixed seed"
    rates_c, _, _ = run(seed=54321)
    assert not np.array_equal(rates_a, rates_c), "Different seeds produced identical profiles"

    # Skip the measured-speed smooth start: the first C1 transition from 0 to a
    # random target lasts up to pi*11/(2*8) ~= 2.16 s.
    settled = rates_a[int(2.5 / dt) :]
    assert float(np.max(settled)) <= -vrc.omega_min_rad_s + 1e-6
    assert float(np.min(settled)) >= -vrc.omega_max_rad_s - 1e-6
    accel = np.diff(rates_a) / dt
    assert float(np.max(np.abs(accel))) <= vrc.max_accel_rad_s2 * 1.02, float(np.max(np.abs(accel)))

    assert len(targets) > 10
    steps = [abs(b - a) for a, b in zip(targets, targets[1:])]
    assert min(steps) >= vrc.min_step_rad_s - 1e-6, min(steps)
    assert max(targets) - min(targets) > vrc.min_step_rad_s

    assert all(vrc.dwell_min_s - 1e-6 <= d <= vrc.dwell_max_s + 2 * dt for d in dwell_s), dwell_s

    print(
        f"[PASS] VariableRotorProfile: |w|=[{abs(max(settled)):.2f}, {abs(min(settled)):.2f}] rad/s "
        f"(dir sign={vrc.direction:+.0f}), |alpha|max={float(np.max(np.abs(accel))):.2f} rad/s^2, "
        f"{len(targets)} targets over {duration_s:.0f}s, min step={min(steps):.2f} rad/s, "
        f"dwell=[{min(dwell_s):.2f}, {max(dwell_s):.2f}]s, seed-deterministic"
    )


def test_mujoco_variable_rotor():
    xml_path = build_mjcf(output_path=DEFAULT_OUTPUT, use_decimated=True)
    model = mujoco.MjModel.from_xml_path(str(xml_path))

    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    rotor_cfg = load_chassis_rotor_config(DEFAULT_SENTRY_YAML)
    data = mujoco.MjData(model)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)

    profile = VariableRotorProfile()
    profile.reset(0.0, 2026, rotor_cfg.variable_rotor, rotor_cfg.max_yaw_rate_rad_s)

    control_dt = 0.001
    recs, spins = [], []
    for _ in range(int(4.0 / control_dt)):
        spin = profile.step(control_dt, rotor_cfg.variable_rotor, rotor_cfg.max_yaw_rate_rad_s)
        tel = ctrl.step_dynamics(data, control_dt, chassis_spin_rad_s=spin)
        ctrl.contact.advance(data, control_dt)
        spins.append(spin)
        if data.time >= 0.5:
            recs.append(tel)

    spins = np.array(spins)
    assert float(np.min(spins)) >= -rotor_cfg.variable_rotor.omega_max_rad_s - 1e-6
    assert float(np.max(spins)) <= 0.0
    assert np.ptp(spins[1000:]) > 1.5

    big_rate = np.array([math.degrees(r.big_world_yaw_rate_rad_s) for r in recs])
    err_big = np.array([abs(math.degrees(r.err_big_yaw_rad)) for r in recs])
    err_sm = np.array([abs(math.degrees(r.err_small_world_yaw_rad)) for r in recs])
    err_pit = np.array([abs(math.degrees(r.err_pitch_rad)) for r in recs])
    assert abs(float(np.mean(big_rate)) - 90.0) < 1.0, float(np.mean(big_rate))
    assert float(np.mean(err_big)) < 1.5, float(np.mean(err_big))
    assert float(np.median(err_sm)) < 1.5, float(np.median(err_sm))
    assert float(np.mean(err_pit)) < 1.5, float(np.mean(err_pit))
    print(
        f"[PASS] MuJoCo variable rotor closed loop: spin [{spins.min():+.2f}, {spins.max():+.2f}] rad/s, "
        f"BigYaw={np.mean(big_rate):+.2f} deg/s (err={np.mean(err_big):.2f} deg), "
        f"SmallWorld err={np.median(err_sm):.2f} deg, Pitch err={np.mean(err_pit):.2f} deg"
    )


if __name__ == "__main__":
    test_sentry_yaml_loading()
    test_cpp_yaw_smc_parity()
    test_patrol_kinematic_invariants()
    test_mujoco_dynamics()
    test_omni_kinematics_roundtrip()
    test_chassis_translation_dynamics()
    test_variable_rotor_profile()
    test_mujoco_variable_rotor()
    print("\nALL TESTS PASSED!")

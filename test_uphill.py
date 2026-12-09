"""Slope projection, wheel virtual-work signs, finite terrain and real drive test."""
import math
from pathlib import Path
import mujoco
import numpy as np
from chassis_motion import ChassisMotionParam, slope_compensation, inverse_kinematics
from slope_terrain import DEFAULT_TERRAIN
from patrol_controller import SentryPatrolController, load_config_from_sentry_yaml, DEFAULT_SENTRY_YAML
from visualize_patrol import MovementRecorder


def test_projection_and_allocation():
    p = ChassisMotionParam()
    for degrees in (0, 1, 3, 3.6, 12, -12):
        angle = math.radians(degrees)
        # Ascending +X: body X points up the ramp.
        ry = np.array([[math.cos(angle), 0, -math.sin(angle)],
                       [0, 1, 0], [math.sin(angle), 0, math.cos(angle)]])
        for yaw in np.linspace(0, 2*math.pi, 37):
            rz = np.array([[math.cos(yaw), -math.sin(yaw), 0],
                           [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
            rot = ry @ rz
            c = slope_compensation(rot, p)
            force = np.array([*c.force_body_n, 0.])
            expected = p.mass_kg*9.81*math.sin(angle)*c.gain*ry[:, 0]
            assert np.allclose(rot @ force, expected)
            assert math.isclose(sum(c.wheel_force_n), 0, abs_tol=1e-12)
            # Motor power equals body wrench power for any no-slip twist.
            vx, vy, wz = .31, -.24, .7
            omega = inverse_kinematics(vx, vy, wz, p.wheel_radius_m, p.wheel_to_center_m)
            assert math.isclose(np.dot(c.wheel_torque_nm, omega),
                                np.dot(force, [vx, vy, 0]), abs_tol=1e-10)
            off = slope_compensation(rot, p, False)
            assert not any(off.wheel_torque_nm)
        if abs(degrees) >= 3.6:
            assert math.isclose(c.gain, 1.)
    assert slope_compensation(np.eye(3), p).gain == 0
    # The smoothstep uses the SAME gain for both projected axes.
    print('[PASS] projection, smooth activation, 360-degree yaw, motor sign and zero yaw wrench')


def test_terrain():
    sections = list(DEFAULT_TERRAIN.sections())
    for left, right in zip(sections, sections[1:]):
        assert math.isclose(left[3]+(left[2]-left[1])*left[4], right[3])
    assert DEFAULT_TERRAIN.surface(3, 2)[0] == 0
    assert DEFAULT_TERRAIN.surface(0, 0)[0] == 0
    print('[PASS] finite terrain footprint and continuous ramp seams')


def test_slope_no_drift():
    from diagnostics.slope_drift import run
    for variable in (False, True):
        # Multiple seconds after the rotor ramp expose secular drift and avoid
        # mistaking a favourable phase of periodic motion for position hold.
        result = run(duration=10., variable_rotor=variable)
        assert abs(result['net_x_displacement_m']) < .04, result
        assert abs(result['drift_rate_mps']) < .004, result
        print('[PASS] 13deg slope rotor drift:', result)


def test_contact_velocity_reference():
    from chassis_motion import _cross3
    model = mujoco.MjModel.from_xml_path('assets/sentry_real.xml')
    data = mujoco.MjData(model)
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)
    jac = np.zeros((3, model.nv))
    rng = np.random.default_rng(19)
    for _ in range(100):
        q = rng.normal(size=4)
        data.qpos[3:7] = q/np.linalg.norm(q)
        data.qvel[:] = rng.normal(size=model.nv)
        mujoco.mj_forward(model, data)
        bid = ctrl.bid_chassis
        point = data.xpos[bid]+rng.normal(size=3)*.3
        mujoco.mj_jac(model, data, jac, None, point, bid)
        expected = jac @ data.qvel
        velocity = data.cvel[bid, 3:]+_cross3(data.cvel[bid, :3], point-data.subtree_com[bid])
        np.testing.assert_allclose(velocity, expected, rtol=1e-11, atol=1e-10)
    print('[PASS] Contact-point velocity agrees with MuJoCo Jacobian at 100 random states')


def test_contact_kernel_parity():
    model = mujoco.MjModel.from_xml_path('assets/sentry_real.xml')
    data = mujoco.MjData(model)
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)
    if ctrl.contact._kernel is None:
        print('[SKIP] Native contact kernel not available; Python fallback active')
        return
    rng = np.random.default_rng(7)
    for _ in range(300):
        data.qpos[:3] = [rng.uniform(0, 9), rng.uniform(-2, 2), rng.uniform(.02, .8)]
        q = rng.normal(size=4)
        data.qpos[3:7] = q / np.linalg.norm(q)
        data.qvel[:] = rng.normal(size=model.nv)
        mujoco.mj_forward(model, data)
        ctrl.contact._apply_python(data)
        force = data.qfrc_applied.copy()
        slip = ctrl.contact.last_slip[:]
        normal = ctrl.contact.last_normal[:]
        ctrl.contact.apply(data)
        np.testing.assert_allclose(data.qfrc_applied, force, rtol=1e-11, atol=1e-10)
        np.testing.assert_allclose(ctrl.contact.last_slip, slip, rtol=1e-11, atol=1e-10)
        np.testing.assert_allclose(ctrl.contact.last_normal, normal, rtol=1e-11, atol=1e-10)
    print('[PASS] Native contact equals Python fallback for 300 random states')


def run_drive(output=Path('renders/uphill_validation.csv')):
    model = mujoco.MjModel.from_xml_path('assets/sentry_real.xml')
    data = mujoco.MjData(model)
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)
    recorder = MovementRecorder(every_n=20, motion_param=cfg.chassis_motion)
    samples = []
    # Drive from untouched spawn across both seams, then stop and spin on 12deg.
    for i in range(18000):
        t = i*.001
        vx = .65 if .5 <= t < 10.5 else 0.
        spin = -2. if 12 <= t else 0.
        tel = ctrl.step_dynamics(data, .001, chassis_spin_rad_s=spin, cmd_vx_world_mps=vx)
        recorder.append(tel)
        ctrl.contact.advance(data, .001)
        assert np.all(np.isfinite(data.qpos)), t
        if i % 20 == 0:
            samples.append((t, tel.chassis_x_m, tel.chassis_y_m,
                            math.degrees(tel.slope.tilt_rad), tel.slope.gain, data.qpos[2],
                            tel.chassis_omega_rad_s))
    recorder.write_csv(output)
    a = np.array(samples)
    print('drive final:', a[-1], 'max tilt:', a[:,3].max(), 'x range:', a[:,1].min(), a[:,1].max())
    assert a[:,1].max() > 4.2, 'Did not reach main slope from original spawn'
    main = a[(a[:,1]>3.9) & (a[:,1]<6.)]
    assert len(main) > 20
    assert abs(np.median(main[:,3])-12) < 2., 'Body failed to settle on slope'
    assert np.max(a[:,3]) < 30, 'Unstable ramp entry or spin'
    spinning = a[a[:,0] > 13]
    assert np.mean(abs(spinning[:,6])) > 1., 'Not spinning on main slope'
    assert np.min(spinning[:,1]) > 3.5 and np.max(abs(spinning[:,2])) < 1.1
    print('[PASS] actual ground-to-ramp driving, main-slope hold and spin; CSV:', output)
    return model, data, cfg, tel


if __name__ == '__main__':
    test_projection_and_allocation()
    test_terrain()
    test_contact_velocity_reference()
    test_contact_kernel_parity()
    test_slope_no_drift()
    run_drive()

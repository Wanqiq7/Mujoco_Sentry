"""Headless reproduction of downhill drift; does not modify the scene/config.

Compare production contact integration with --contact-dt 0.00005. Controller stays 1kHz.
"""
from pathlib import Path
import argparse
from dataclasses import replace
import json
import math
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mujoco
import numpy as np
from patrol_controller import (SentryPatrolController, load_config_from_sentry_yaml,
                               DEFAULT_SENTRY_YAML)


def run(angle_deg=13., spin=-6., duration=5., contact_dt=None, variable_rotor=False):
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'assets/sentry_real.xml'))
    control_dt = .001
    if contact_dt is not None:
        if contact_dt <= 0 or not math.isclose(round(control_dt/contact_dt)*contact_dt, control_dt):
            raise ValueError('Contact timestep must divide 0.001 s')
        model.opt.timestep = contact_dt
    data = mujoco.MjData(model)
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    ctrl = SentryPatrolController(model, cfg)
    ctrl.reset(data)
    ctrl.contact.terrain = replace(ctrl.contact.terrain, main_deg=angle_deg)
    angle = math.radians(angle_deg)
    data.qpos[:3] = [5., 0., ctrl.contact.terrain.surface(5., 0.)[0]+.037*math.cos(angle)]
    data.qpos[3:7] = [math.cos(angle/2), 0., -math.sin(angle/2), 0.]
    mujoco.mj_forward(model, data)
    if variable_rotor:
        from chassis_rotor import VariableRotorProfile, load_chassis_rotor_config
        rotor_cfg = load_chassis_rotor_config(DEFAULT_SENTRY_YAML)
        rotor = VariableRotorProfile()
        rotor.reset(0., 1, rotor_cfg.variable_rotor, rotor_cfg.max_yaw_rate_rad_s)
    rows = []
    for step in range(round(duration/control_dt)):
        spin_cmd = (rotor.step(control_dt, rotor_cfg.variable_rotor, rotor_cfg.max_yaw_rate_rad_s)
                    if variable_rotor else spin*min(1., step*control_dt))
        tel = ctrl.step_dynamics(data, control_dt, chassis_spin_rad_s=spin_cmd)
        ctrl.contact.advance(data, control_dt)
        rows.append([data.time, data.qpos[0], data.qpos[1],
                     max(abs(v) for v in tel.wheel_omega_rad_s),
                     max(abs(v) for v in tel.wheel_torque_nm), tel.slope.gain])
    samples = np.array(rows)
    tail = samples[samples[:, 0] > duration-1.]
    settled = samples[samples[:, 0] > min(1., duration/2)]
    drift_rate = float(np.polyfit(settled[:, 0], settled[:, 1], 1)[0])
    return dict(drift_rate_mps=drift_rate, variable_rotor=variable_rotor, angle_deg=angle_deg, spin_command_rad_s=spin, duration_s=duration,
                control_dt_s=control_dt,
                contact_update_dt_s=float(model.opt.timestep),
                net_x_displacement_m=float(data.qpos[0]-5.),
                last_second_x_displacement_m=float(tail[-1, 1]-tail[0, 1]),
                tail_max_wheel_speed_rad_s=float(tail[:, 3].max()),
                tail_max_motor_torque_nm=float(tail[:, 4].max()),
                tail_min_gain=float(tail[:, 5].min()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--angle', type=float, default=13.)
    parser.add_argument('--spin', type=float, default=-6.)
    parser.add_argument('--duration', type=float, default=5.)
    parser.add_argument('--contact-dt', type=float)
    parser.add_argument('--variable-rotor', action='store_true')
    parser.add_argument('--check', action='store_true', help='Fail if net downhill displacement exceeds 3cm')
    args = parser.parse_args()
    result = run(args.angle, args.spin, args.duration, args.contact_dt, args.variable_rotor)
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    if args.check:
        assert abs(result['drift_rate_mps']) < .004, result
        assert abs(result['net_x_displacement_m']) < max(.03, .004*args.duration), 'Downhill drift exceeds 3cm with compensation enabled'

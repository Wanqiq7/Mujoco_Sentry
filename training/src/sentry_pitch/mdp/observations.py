import torch


def truth(env):
    data = env.sim.data
    c = env.robot["calibration"]
    q = c["joint_sign"] * (data.qpos[:, env.qadr] - c["cad_zero_rad"])
    v = c["joint_sign"] * data.qvel[:, env.vadr]
    rotation = data.site_xmat[:, env.site_id].reshape(-1, 3, 3)
    theta = c["control_pitch_sign"] * torch.atan2(
        -rotation[:, 2, 0], torch.hypot(rotation[:, 0, 0], rotation[:, 1, 0])
    )
    roll = torch.atan2(rotation[:, 2, 1], rotation[:, 2, 2])
    gyro = data.sensordata[:, env.gyro_adr : env.gyro_adr + 3]
    rate = c["control_pitch_sign"] * gyro[:, 1] * torch.cos(roll) + gyro[:, 2] * torch.sin(roll)
    return torch.stack((theta, q, rate, v), dim=-1)


def build(env):
    sensor = env.sensor_queue[env.indices, env.sensor_delay]
    ref = env.commands.get()
    raw = torch.cat(
        (sensor, (ref[:, 0] - sensor[:, 0]).unsqueeze(1), ref[:, 1:], env.command.unsqueeze(1)),
        dim=1,
    )
    return (raw - env.offset) / env.scale

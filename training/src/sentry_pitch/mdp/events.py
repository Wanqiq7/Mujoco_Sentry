import mujoco_warp as mjwarp
import numpy as np
import torch

FIELDS = ("body_mass", "body_inertia", "body_ipos", "dof_damping", "dof_frictionloss")


def quantize(x, limits, bits):
    low, high = limits
    return (
        np.floor((np.clip(x, low, high) - low) * (2**bits - 1) / (high - low) + 0.5)
        * (high - low)
        / (2**bits - 1)
        + low
    )


def reset_physics(env, ids):
    mode = env.stage["randomization"]
    n = len(ids)
    draw = lambda lo, hi: torch.empty(n, device=env.device).uniform_(lo, hi)
    for field in FIELDS:
        getattr(env.sim.model, field)[ids] = env.sim.get_default_field(field)
    if mode != "none":
        mass = draw(0.9, 1.1)
        env.sim.model.body_mass[ids, env.body_id] *= mass
        env.sim.model.body_inertia[ids, env.body_id] *= mass[:, None]
        env.sim.model.body_ipos[ids, env.body_id] += torch.empty(n, 3, device=env.device).uniform_(
            -0.003, 0.003
        )
        env.sim.model.dof_damping[ids, env.vadr] *= draw(0.5, 1.5)
        env.sim.model.dof_frictionloss[ids, env.vadr] *= draw(0.5, 1.5)
    env.sim.recompute_constants(mjwarp.SetConstGroup.ALL)
    full = mode == "full"
    env.motor_gain[ids] = draw(0.9, 1.1) if full else 1
    env.sensor_delay[ids] = torch.randint(0, 3, (n,), device=env.device) if full else 0
    env.command_delay[ids] = torch.randint(0, 3, (n,), device=env.device) if full else 0
    env.noise[ids, :2] = draw(0, np.deg2rad(0.05))[:, None] if full else 0
    env.noise[ids, 2:] = draw(0, 0.02)[:, None] if full else 0
    env.protocol_on[ids] = full


def sample_sensors(env):
    sensor = env.truth.clone()
    protocol = env.robot["protocol"]
    for index, limits, bits in (
        (1, protocol["position_range_rad"], protocol["position_bits"]),
        (3, protocol["velocity_range_rad_s"], protocol["velocity_bits"]),
    ):
        low, high = limits
        value = sensor[:, index]
        # Encoder quantization happens in the driver's absolute coordinate.
        if index == 1:
            value = value + env.robot["calibration"]["firmware_zero_rad"]
        count = torch.floor((value.clamp(low, high) - low) * (2**bits - 1) / (high - low) + 0.5)
        value = count * (high - low) / (2**bits - 1) + low
        if index == 1:
            value = value - env.robot["calibration"]["firmware_zero_rad"]
        sensor[:, index] = torch.where(env.protocol_on, value, sensor[:, index])
    return sensor + torch.randn_like(sensor) * env.noise

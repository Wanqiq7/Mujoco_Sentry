"""Seeded physical and sensor inputs shared by both independent evaluators."""

import math

import numpy as np


def sample_case(case):
    rng = np.random.default_rng(case["seed"])
    full = case["mode"] == "full"
    corner = case.get("corner")
    mass, shift, friction = 1.0, np.zeros(3), np.ones(2)
    if full:
        mass = rng.uniform(0.9, 1.1) if corner is None else (0.9 if corner & 1 else 1.1)
        shift = (
            rng.uniform(-0.003, 0.003, 3)
            if corner is None
            else np.full(3, 0.003 if corner & 2 else -0.003)
        )
        friction = (
            rng.uniform(0.5, 1.5, 2) if corner is None else np.full(2, 0.5 if corner & 4 else 1.5)
        )
    sensor_delay = int(rng.integers(0, 3)) if full and corner is None else (2 if full else 0)
    motor_delay = int(rng.integers(0, 3)) if full and corner is None else (2 if full else 0)
    gain = rng.uniform(0.9, 1.1) if full and corner is None else (0.9 if full else 1.0)
    noise = (
        np.array([math.radians(0.05)] * 2 + [0.02] * 2) * rng.uniform(0, 1, 4)
        if full
        else np.zeros(4)
    )
    return rng, {
        "mass_scale": mass,
        "com_shift_m": shift.tolist(),
        "friction_scales": friction.tolist(),
        "sensor_delay_ms": sensor_delay,
        "actuator_delay_ms": motor_delay,
        "motor_gain": gain,
        "noise_std": noise.tolist(),
    }

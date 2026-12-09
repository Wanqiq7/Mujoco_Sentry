#!/usr/bin/env python3
"""Faithful Python port of the PLDX_Template_mc02 variable-speed rotor mode.

Source of truth in /home/wanqiq/Sentry/PLDX_Template_mc02:
  - Modules/GUET-PLDX/Chassis/Omni.hpp
      * Pldx::ChassisControl::VariableRotorConfig
      * Pldx::ChassisControl::VariableRotorProfile  (ROTOR_VARIABLE, Mode::5)
      * Omni::MakeVariableRotorConfig / UpdateCMD max_yaw_rate derivation
  - User/RobotConfig/sentry.yaml  (chassis_param.variable_rotor_*)

The profile produces a same-direction, non-periodic spin rate: random target
magnitudes with random dwell times, joined by half-cosine C1 transitions whose
peak angular acceleration is bounded by ``max_accel_rad_s2``.  A deterministic
xorshift32 seed keeps host/simulation runs reproducible.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import re
from typing import Optional

from patrol_controller import DEFAULT_SENTRY_YAML


UINT32_MASK = 0xFFFFFFFF
OMNI_MOTOR_MAX_OMEGA = 52.0  # Omni.hpp: wheel output-shaft max speed, rad/s


@dataclass
class VariableRotorConfig:
    """Matches Pldx::ChassisControl::VariableRotorConfig (Omni.hpp:144-156)."""

    omega_min_rad_s: float = 5.0
    omega_max_rad_s: float = 11.0
    min_step_rad_s: float = 2.5
    max_accel_rad_s2: float = 8.0
    dwell_min_s: float = 0.25
    dwell_max_s: float = 0.85
    direction: float = -1.0  # <0 negative spin, >=0 positive spin


@dataclass
class ChassisRotorParam:
    """Chassis geometry plus the ROTOR_VARIABLE profile parameters."""

    wheel_radius_m: float = 0.075
    wheel_to_center_m: float = 0.245
    motor_max_omega_rad_s: float = OMNI_MOTOR_MAX_OMEGA
    variable_rotor: VariableRotorConfig = field(default_factory=VariableRotorConfig)
    config_source: str = "defaults"

    @property
    def max_yaw_rate_rad_s(self) -> float:
        """Omni.hpp:757-761 / 818-820 — wheel speed limit mapped to yaw rate."""
        if self.wheel_to_center_m <= 0.0:
            return 0.0
        return self.wheel_radius_m * self.motor_max_omega_rad_s / self.wheel_to_center_m


@dataclass
class _SanitizedConfig:
    omega_min: float = 0.0
    omega_max: float = 0.0
    min_step: float = 0.0
    max_accel: float = 0.0
    dwell_min: float = 0.0
    dwell_max: float = 0.0
    sign: float = -1.0


def _finite_positive_or_zero(value: float) -> float:
    return value if (math.isfinite(value) and value > 0.0) else 0.0


def _sanitize(raw: VariableRotorConfig, max_yaw_rate: float) -> _SanitizedConfig:
    """Exact port of VariableRotorProfile::Sanitize (Omni.hpp:243-261)."""
    limit = _finite_positive_or_zero(max_yaw_rate)
    omega_min = min(max(_finite_positive_or_zero(raw.omega_min_rad_s), 0.0), limit)
    omega_max = min(max(_finite_positive_or_zero(raw.omega_max_rad_s), omega_min), limit)
    span = omega_max - omega_min
    min_step = min(max(_finite_positive_or_zero(raw.min_step_rad_s), 0.0), 0.5 * span)
    max_accel = _finite_positive_or_zero(raw.max_accel_rad_s2)
    dwell_min = _finite_positive_or_zero(raw.dwell_min_s)
    dwell_max = max(dwell_min, _finite_positive_or_zero(raw.dwell_max_s))
    sign = 1.0 if (math.isfinite(raw.direction) and raw.direction >= 0.0) else -1.0
    return _SanitizedConfig(omega_min, omega_max, min_step, max_accel, dwell_min, dwell_max, sign)


def _mix_seed(seed: int) -> int:
    """Exact port of VariableRotorProfile::MixSeed (Omni.hpp:263-269)."""
    x = (seed ^ 0x9E3779B9) & UINT32_MASK
    x = (x ^ ((x << 13) & UINT32_MASK)) & UINT32_MASK
    x = (x ^ (x >> 17)) & UINT32_MASK
    x = (x ^ ((x << 5) & UINT32_MASK)) & UINT32_MASK
    return x if x != 0 else 0x6D2B79F5


class VariableRotorProfile:
    """Exact port of Pldx::ChassisControl::VariableRotorProfile (Omni.hpp:163-329)."""

    def __init__(self) -> None:
        self.reset_state()

    def reset_state(self) -> None:
        self.rng_state = 0x6D2B79F5
        self.current_mag = 0.0
        self.start_mag = 0.0
        self.target_mag = 0.0
        self.transition_elapsed_s = 0.0
        self.transition_duration_s = 0.0
        self.dwell_remaining_s = 0.0
        self.active = False
        self.transitioning = False

    def reset(
        self,
        measured_wz_rad_s: float,
        seed: int,
        raw_config: VariableRotorConfig,
        max_yaw_rate: float,
    ) -> None:
        cfg = _sanitize(raw_config, max_yaw_rate)
        self.rng_state = _mix_seed(int(seed) & UINT32_MASK)
        signed_measured = (
            measured_wz_rad_s * cfg.sign if math.isfinite(measured_wz_rad_s) else 0.0
        )
        self.current_mag = min(max(signed_measured, 0.0), cfg.omega_max)
        self.active = True
        self._start_transition(self._pick_next_target(self.current_mag, cfg), cfg)

    def deactivate(self) -> None:
        self.active = False

    def is_active(self) -> bool:
        return self.active

    @property
    def transition_progress(self) -> float:
        """Fractional progress of the current C1 transition, 0..1."""
        if not self.transitioning or self.transition_duration_s <= 0.0:
            return 0.0
        return min(1.0, max(0.0, self.transition_elapsed_s / self.transition_duration_s))

    def step(
        self,
        dt_s: float,
        raw_config: VariableRotorConfig,
        max_yaw_rate: float,
    ) -> float:
        """Advance the profile by ``dt_s`` and return the signed yaw rate, rad/s."""
        cfg = _sanitize(raw_config, max_yaw_rate)
        if not self.active:
            self.reset(0.0, self.rng_state, raw_config, max_yaw_rate)

        if not (math.isfinite(dt_s) and dt_s > 0.0):
            return cfg.sign * min(max(self.current_mag, 0.0), cfg.omega_max)

        remaining_dt = dt_s
        for _ in range(8):
            if remaining_dt <= 0.0:
                break
            if self.transitioning:
                self.transition_elapsed_s += remaining_dt
                if self.transition_elapsed_s >= self.transition_duration_s:
                    remaining_dt = self.transition_elapsed_s - self.transition_duration_s
                    self.current_mag = self.target_mag
                    self.transitioning = False
                    self.dwell_remaining_s = self._sample_dwell(cfg)
                    if self.dwell_remaining_s <= 0.0 and cfg.max_accel <= 0.0:
                        break
                else:
                    u = self.transition_elapsed_s / self.transition_duration_s
                    self.current_mag = self.start_mag + (self.target_mag - self.start_mag) * 0.5 * (
                        1.0 - math.cos(math.pi * u)
                    )
                    remaining_dt = 0.0
            else:
                if remaining_dt >= self.dwell_remaining_s:
                    remaining_dt -= self.dwell_remaining_s
                    self.dwell_remaining_s = 0.0
                    self._start_transition(self._pick_next_target(self.current_mag, cfg), cfg)
                    if not self.transitioning and self.dwell_remaining_s <= 0.0:
                        break
                else:
                    self.dwell_remaining_s -= remaining_dt
                    remaining_dt = 0.0

        self.current_mag = min(max(self.current_mag, 0.0), cfg.omega_max)
        return cfg.sign * self.current_mag

    # -- internals ---------------------------------------------------------

    def _next_unit_float(self) -> float:
        x = self.rng_state if self.rng_state != 0 else 0x6D2B79F5
        x = (x ^ ((x << 13) & UINT32_MASK)) & UINT32_MASK
        x = (x ^ (x >> 17)) & UINT32_MASK
        x = (x ^ ((x << 5) & UINT32_MASK)) & UINT32_MASK
        self.rng_state = x
        return float(x >> 8) * (1.0 / 16777216.0)

    def _pick_next_target(self, from_mag: float, cfg: _SanitizedConfig) -> float:
        """Exact port of VariableRotorProfile::PickNextTarget (Omni.hpp:280-297)."""
        if cfg.omega_max <= cfg.omega_min:
            return cfg.omega_min
        low_end = min(cfg.omega_max, from_mag - cfg.min_step)
        low_len = max(0.0, low_end - cfg.omega_min)
        high_start = max(cfg.omega_min, from_mag + cfg.min_step)
        high_len = max(0.0, cfg.omega_max - high_start)
        total_len = low_len + high_len
        if total_len <= 1e-6:
            return cfg.omega_min + self._next_unit_float() * (cfg.omega_max - cfg.omega_min)
        sample = self._next_unit_float() * total_len
        if sample < low_len:
            return cfg.omega_min + sample
        return high_start + (sample - low_len)

    def _sample_dwell(self, cfg: _SanitizedConfig) -> float:
        return cfg.dwell_min + self._next_unit_float() * (cfg.dwell_max - cfg.dwell_min)

    def _start_transition(self, next_target: float, cfg: _SanitizedConfig) -> None:
        """Exact port of VariableRotorProfile::StartTransition (Omni.hpp:303-318)."""
        self.start_mag = self.current_mag
        self.target_mag = min(max(next_target, cfg.omega_min), cfg.omega_max)
        delta = abs(self.target_mag - self.start_mag)
        self.transition_elapsed_s = 0.0
        if cfg.max_accel > 0.0 and delta > 1e-6:
            self.transition_duration_s = math.pi * delta / (2.0 * cfg.max_accel)
            self.transitioning = True
        else:
            self.current_mag = self.target_mag
            self.transition_duration_s = 0.0
            self.transitioning = False
            self.dwell_remaining_s = self._sample_dwell(cfg)


def load_chassis_rotor_config(yaml_path: Path = DEFAULT_SENTRY_YAML) -> ChassisRotorParam:
    """Zero-dependency extractor for the Chassis ROTOR_VARIABLE parameters."""
    cfg = ChassisRotorParam()
    if not yaml_path.exists():
        return cfg

    text = yaml_path.read_text(encoding="utf-8")

    def find_float(key: str) -> Optional[float]:
        m = re.search(rf"^\s*{key}:\s*([+-]?[0-9.eE+-]+)", text, re.M)
        return float(m.group(1)) if m else None

    for key, attr in (
        ("wheel_radius", "wheel_radius_m"),
        ("wheel_to_center", "wheel_to_center_m"),
    ):
        val = find_float(key)
        if val is not None:
            setattr(cfg, attr, val)

    for key, attr in (
        ("variable_rotor_omega_min_rad_s", "omega_min_rad_s"),
        ("variable_rotor_omega_max_rad_s", "omega_max_rad_s"),
        ("variable_rotor_min_step_rad_s", "min_step_rad_s"),
        ("variable_rotor_max_accel_rad_s2", "max_accel_rad_s2"),
        ("variable_rotor_dwell_min_s", "dwell_min_s"),
        ("variable_rotor_dwell_max_s", "dwell_max_s"),
        ("variable_rotor_direction", "direction"),
    ):
        val = find_float(key)
        if val is not None:
            setattr(cfg.variable_rotor, attr, val)

    cfg.config_source = str(yaml_path)
    return cfg

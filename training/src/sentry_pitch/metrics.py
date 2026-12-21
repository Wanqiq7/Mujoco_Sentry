"""Identical physical statistics for native Python and formal firmware traces."""

import math

import numpy as np

from .trajectory import Quintic


def tracking_metrics(rows, case, duration, dt=0.001, world_offset=0.0):
    array = np.asarray(rows)
    start = Quintic(0, case["target"]).duration + 1 if case["kind"] == "hold" else 1.0
    selected = array[array[:, 0] >= start]
    startup = array[array[:, 0] < start]
    metrics = {
        "steps": len(array),
        "duration_s": duration,
        "statistics_start_s": start,
        "valid_statistics": bool(len(selected)),
        "arrival_time_s": None,
        "overshoot_deg": None,
    }
    if len(selected):
        error = np.rad2deg(selected[:, 1] - selected[:, 2])
        observed = np.rad2deg(selected[:, 1] - selected[:, 3])
        metrics.update(
            rms_deg=float(np.sqrt(np.mean(error**2))),
            p99_deg=float(np.quantile(abs(error), 0.99)),
            observed_rms_deg=float(np.sqrt(np.mean(observed**2))),
            slew_rms_nm_s=float(np.sqrt(np.mean(selected[:, 8] ** 2))),
            delta_p99_nm=float(np.quantile(abs(selected[:, 8] * dt), 0.99)),
            torque_rms_nm=float(np.sqrt(np.mean(selected[:, 6] ** 2))),
            saturation_fraction=float(np.mean(abs(selected[:, 6]) >= 1.9999)),
            slew_peak_nm_s=float(np.max(abs(selected[:, 8]))),
        )
    if len(array):
        metrics["max_speed_rad_s"] = float(np.max(abs(array[:, 9])))
    if len(startup):
        metrics.update(
            startup_max_error_deg=float(np.max(np.rad2deg(abs(startup[:, 1] - startup[:, 2])))),
            startup_max_speed_rad_s=float(np.max(abs(startup[:, 9]))),
        )
        if case["kind"] == "hold":
            target = case["target"] + world_offset
            direction = np.sign(case["target"])
            metrics["overshoot_deg"] = float(
                np.rad2deg(max(0, np.max(direction * (startup[:, 2] - target))))
            )
    if case["kind"] == "hold" and len(array):
        band = math.radians(0.5 if case["mode"] == "full" else 0.2)
        in_band = abs(array[:, 2] - case["target"] - world_offset) <= band
        window = round(0.5 / dt)
        if len(array) >= window:
            consecutive = np.convolve(in_band.astype(int), np.ones(window, dtype=int), "valid")
            arrival = np.flatnonzero(consecutive == window)
            metrics["arrival_time_s"] = float(array[arrival[0], 0]) if len(arrival) else None
    return metrics


def passed_metrics(metrics, case, config, failure):
    threshold = config["thresholds"]["full" if case["mode"] == "full" else "nominal"]
    return bool(
        not failure
        and metrics["valid_statistics"]
        and metrics["steps"] == round(config["duration_s"] / 0.001)
        and metrics["rms_deg"]
        <= threshold["hold_rms_deg" if case["kind"] == "hold" else "tracking_rms_deg"]
        and metrics["p99_deg"] <= threshold["p99_deg"]
        and metrics["slew_rms_nm_s"] <= threshold["slew_rms_nm_s"]
        and metrics["delta_p99_nm"] <= threshold["delta_p99_nm"]
    )

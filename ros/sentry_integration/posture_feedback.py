"""Decode ordered posture feedback belonging to the current simulation run."""
import json
import math
import os


def posture_sample(consumer, message):
    try:
        state = json.loads(message.data)
    except (TypeError, ValueError):
        return None
    if not isinstance(state, dict) or not isinstance(state.get("ready"), bool):
        return None
    # Simulation time repeats across resets, so use the launch epoch first.
    if state.get("sim_epoch") != os.environ.get("SENTRY_SIM_EPOCH"):
        return None
    t = state.get("sim_time_s")
    if (type(t) not in (float, int) or t < 0
            or not math.isfinite(t) ):
        return None
    # Each consumer is recreated on full reset. A packet delayed within
    # the current epoch must not undo newer feedback, including posture changes.
    if t < getattr(consumer, "_last_posture_stamp", 0.):
        return None
    consumer._last_posture_stamp = t
    return state, t

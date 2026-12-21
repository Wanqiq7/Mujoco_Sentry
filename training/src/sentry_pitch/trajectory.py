"""Analytic joint-space PVA, with zero velocity/acceleration at joins."""

import math
from dataclasses import dataclass


@dataclass
class Quintic:
    start: float
    end: float
    duration: float = 0.0

    def __post_init__(self):
        distance = abs(self.end - self.start)
        minimum = max(1.875 * distance / 2.0, math.sqrt(5.774 * distance / 20), 0.2)
        self.duration = max(self.duration, minimum)

    def at(self, time):
        u = min(1.0, max(0.0, time / self.duration))
        delta = self.end - self.start
        return (
            self.start + delta * (10 * u**3 - 15 * u**4 + 6 * u**5),
            delta * (30 * u**2 - 60 * u**3 + 30 * u**4) / self.duration,
            delta * (60 * u - 180 * u**2 + 120 * u**3) / self.duration**2,
        )


def reference_at(kind, time, initial, target, bounds):
    """A fixed one-second smooth lead-in; sine envelope has C2 joins."""
    low, high = bounds
    if kind == "hold":
        return Quintic(initial, target).at(time)
    center = (low + high) / 2
    intro = Quintic(initial, center, 1.0)
    if time < intro.duration:
        return intro.at(time)
    elapsed = time - intro.duration
    if kind == "sine":
        amplitude, frequency = (high - low) / 2, 0.55
        w = 2 * math.pi * frequency
        if amplitude * w > 2 or amplitude * w * w > 20:
            raise ValueError("Sine outside PVA envelope")
        # Smoothly ramp amplitude over 3 s. Analytic product derivatives.
        u = min(elapsed / 3, 1)
        ramp = 10 * u**3 - 15 * u**4 + 6 * u**5
        rd = (30 * u * u - 60 * u**3 + 30 * u**4) / 3
        rdd = (60 * u - 180 * u * u + 120 * u**3) / 9
        s, c = math.sin(w * elapsed), math.cos(w * elapsed)
        return (
            center + amplitude * ramp * s,
            amplitude * (rd * s + ramp * w * c),
            amplitude * (rdd * s + 2 * rd * w * c - ramp * w * w * s),
        )
    # The first half starts at the center, then traverses both endpoints.
    first = Quintic(center, high)
    if elapsed < first.duration:
        return first.at(elapsed)
    elapsed -= first.duration
    segment = Quintic(high, low)
    index = int(elapsed / segment.duration)
    if index % 2:
        segment = Quintic(low, high)
    if kind == "reversal":  # finite holds at the ends, then C2 reversal
        period = segment.duration + 0.4
        index = int(elapsed / period)
        segment = Quintic(high, low) if index % 2 == 0 else Quintic(low, high)
        return segment.at(min(elapsed % period, segment.duration))
    return segment.at(elapsed % segment.duration)

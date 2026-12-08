"""Simulated radar scene: a lead car ahead that brakes hard.

Truth is the gap (range) between your car and the lead car. The radar
returns that gap with noise, sometimes drops a frame, and sometimes
returns a wild value (a ghost target or multipath reflection).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class Scene:
    t: np.ndarray
    true_range: np.ndarray
    true_rate: np.ndarray
    meas: np.ndarray          # NaN where the frame was dropped
    is_outlier: np.ndarray


def make_scene(seed: int = 7, dt: float = 0.05, duration: float = 10.5,
               sigma_z: float = 1.0, p_drop: float = 0.05,
               p_outlier: float = 0.02) -> Scene:
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, duration, dt)
    n = len(t)

    # Relative acceleration profile (m/s^2): cruise, lead brakes, then holds.
    acc = np.zeros(n)
    acc[(t >= 4.0) & (t < 7.0)] = -3.0       # lead brakes: gap closes faster
    acc[(t >= 7.0) & (t < 9.0)] = +2.0       # lead eases off, gap opens

    rate = np.zeros(n)
    rng_true = np.zeros(n)
    rate[0] = -2.0                            # starts closing slowly
    rng_true[0] = 60.0
    for k in range(1, n):
        rate[k] = rate[k - 1] + acc[k - 1] * dt
        rng_true[k] = rng_true[k - 1] + rate[k - 1] * dt

    meas = rng_true + rng.normal(0.0, sigma_z, n)
    is_out = rng.random(n) < p_outlier
    meas[is_out] += rng.choice([-1, 1], is_out.sum()) * rng.uniform(12, 25, is_out.sum())
    drop = rng.random(n) < p_drop
    meas[drop] = np.nan
    is_out &= ~drop
    return Scene(t, rng_true, rate, meas, is_out)

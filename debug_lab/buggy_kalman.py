"""BUGGY COPY for the debugging lab. Three bugs are planted. Find them.

1-D constant-velocity Kalman filter for tracking a radar target.

State  x = [range (m), range-rate (m/s)]
Radar measures range only (z), so the filter must *infer* the speed.
"""
from __future__ import annotations

import numpy as np


class KalmanCV:
    """Constant-velocity Kalman filter with outlier gating.

    Parameters
    ----------
    dt      : time between radar frames, in seconds.
    sigma_a : process noise, std-dev of unmodelled acceleration (m/s^2).
              Where it is used: sets Q. Problem it prevents: too small and
              the filter lags when the target brakes; too big and it
              passes measurement noise straight through.
    sigma_z : radar range noise, std-dev (m). Sets R.
    gate    : Mahalanobis gate (in sigma). A measurement further than this
              from the prediction is treated as an outlier and ignored.
    """

    def __init__(self, dt: float, sigma_a: float, sigma_z: float,
                 x0: np.ndarray, p0: np.ndarray, gate: float = 4.0,
                 reacquire_after: int = 5):
        self.dt = float(dt)
        self.F = np.array([[1.0, self.dt], [0.0, 1.0]])
        self.H = np.array([[1.0, 0.0]])
        # Discrete white-noise-acceleration model
        g = np.array([[0.5 * self.dt ** 2], [self.dt]])
        self.Q = (g @ g.T) * sigma_a
        self.R = np.array([[sigma_z ** 2]])
        self.x = np.asarray(x0, dtype=float).reshape(2, 1)
        self.P = np.asarray(p0, dtype=float).copy()
        self.gate = float(gate)
        self.last_nis: float | None = None   # for consistency checks
        self.last_accepted = False
        # Gate lock-out protection. Where: after a hard manoeuvre the
        # prediction can fall behind the truth. Problem it prevents: the gate
        # then rejects every good measurement and the track is lost forever.
        self.reacquire_after = int(reacquire_after)
        self.consecutive_rejects = 0
        self.p_reset = np.diag([sigma_z ** 2, 10.0 ** 2])
        self.reacquisitions = 0

    # ---- step 1: predict ------------------------------------------------
    def predict(self) -> np.ndarray:
        """Move the estimate forward by dt. Uncertainty grows."""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        return self.x.copy()

    # ---- step 2: update -------------------------------------------------
    def update(self, z: float | None) -> np.ndarray:
        """Correct with a measurement. z=None means a dropped frame."""
        self.last_nis = None
        self.last_accepted = False
        if z is None:                       # radar missed the target
            return self.x.copy()

        y = np.array([[z]]) - self.H @ self.x          # innovation
        S = self.H @ self.P @ self.H.T + self.R        # innovation covariance
        nis = float((y.T @ np.linalg.inv(S) @ y)[0, 0])  # normalised innovation^2
        self.last_nis = nis
        if nis > self.gate:            # outlier: do not trust it
            self.consecutive_rejects += 1
            if self.consecutive_rejects >= self.reacquire_after:
                # Several "outliers" in a row are not outliers: the track
                # is wrong. Restart from the measurement, keep the speed.
                self.x[0, 0] = z
                self.P = self.p_reset.copy()
                self.consecutive_rejects = 0
                self.reacquisitions += 1
            return self.x.copy()
        self.consecutive_rejects = 0

        K = self.P @ self.H.T @ np.linalg.inv(S)       # Kalman gain
        self.x = self.x + K @ y
        # Joseph form keeps P symmetric and positive-definite
        I_KH = np.eye(2) - K @ self.H
        self.last_accepted = True
        return self.x.copy()

    def step(self, z: float | None) -> np.ndarray:
        self.predict()
        return self.update(z)


def time_to_collision(range_m: float, range_rate_mps: float) -> float:
    """TTC in seconds. Returns inf if the gap is not closing."""
    if range_rate_mps >= -1e-6:
        return float("inf")
    return range_m / -range_rate_mps

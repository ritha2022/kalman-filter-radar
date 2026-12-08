"""Run the tracker on the simulated scene, print numbers, save plots.

    python -m radar_tracker.run_demo
"""
from __future__ import annotations

import pathlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .kalman import KalmanCV, time_to_collision
from .sim import make_scene

OUT = pathlib.Path(__file__).resolve().parents[2] / "docs"


def run(seed: int = 7, sigma_a: float = 3.0, sigma_z: float = 1.0):
    # sigma_a = 3.0 m/s^2 matches the hardest manoeuvre in the scene (lead
    # car brakes at 3 m/s^2). Q must cover real manoeuvres, or the filter lags.
    sc = make_scene(seed=seed, sigma_z=sigma_z)
    dt = float(sc.t[1] - sc.t[0])
    # Track initiation. Where: the very first frames of a new target.
    # Problem it prevents: one ghost in frame 0 would start the track 15 m off
    # and the gate would then reject the good measurements. The median of the
    # first three valid frames ignores a single ghost.
    first = float(np.median([m for m in sc.meas if not np.isnan(m)][:3]))
    kf = KalmanCV(dt, sigma_a, sigma_z,
                  x0=np.array([first, 0.0]),
                  p0=np.diag([sigma_z ** 2, 10.0 ** 2]))
    n = len(sc.t)
    est = np.zeros((n, 2))
    nis = np.full(n, np.nan)
    accepted = np.zeros(n, dtype=bool)
    for k in range(n):
        z = None if np.isnan(sc.meas[k]) else float(sc.meas[k])
        x = kf.step(z)
        est[k] = x.ravel()
        if kf.last_nis is not None:
            nis[k] = kf.last_nis
        accepted[k] = kf.last_accepted
    return sc, est, nis, accepted


def rmse(a, b):
    return float(np.sqrt(np.nanmean((a - b) ** 2)))


def main():
    # Seed 14 is shown because its first frame is a ghost: it exercises the
    # initiation and gating code. Aggregate numbers over 30 seeds are in README.
    sc, est, nis, accepted = run(seed=14)
    OUT.mkdir(exist_ok=True)

    raw_err = rmse(sc.meas, sc.true_range)
    raw_clean = rmse(sc.meas[~sc.is_outlier], sc.true_range[~sc.is_outlier])
    kf_err = rmse(est[:, 0], sc.true_range)
    rate_err = rmse(est[:, 1], sc.true_rate)
    ok = ~np.isnan(nis) & accepted
    print(f"Frames: {len(sc.t)}  dropped: {int(np.isnan(sc.meas).sum())}  "
          f"outliers injected: {int(sc.is_outlier.sum())}  "
          f"outliers rejected by gate: "
          f"{int((sc.is_outlier & ~accepted).sum())}")
    print(f"Range RMSE  raw radar (incl. outliers): {raw_err:5.2f} m")
    print(f"Range RMSE  raw radar (outliers removed): {raw_clean:5.2f} m")
    print(f"Range RMSE  Kalman filter:                {kf_err:5.2f} m")
    print(f"Speed RMSE  Kalman filter:                {rate_err:5.2f} m/s")
    print(f"Mean NIS over accepted updates: {np.mean(nis[ok]):.2f}  (ideal ~1.0)")

    # ---- plot 1: range tracking ---------------------------------------
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    ax[0].plot(sc.t, sc.true_range, "k", lw=2, label="truth")
    good = ~np.isnan(sc.meas) & ~sc.is_outlier
    ax[0].plot(sc.t[good], sc.meas[good], ".", ms=3, color="tab:gray", label="radar")
    ax[0].plot(sc.t[sc.is_outlier], sc.meas[sc.is_outlier], "x", color="tab:red",
               label="outliers (ghosts)")
    ax[0].plot(sc.t, est[:, 0], color="tab:blue", lw=1.8, label="Kalman estimate")
    ax[0].set_ylabel("range to lead car (m)")
    ax[0].legend(loc="upper right")
    ax[0].set_title("Radar range tracking with dropouts and ghost targets")
    ax[1].plot(sc.t, sc.true_rate, "k", lw=2, label="true range-rate")
    ax[1].plot(sc.t, est[:, 1], color="tab:blue", lw=1.8, label="estimated (never measured!)")
    ax[1].set_ylabel("range-rate (m/s)")
    ax[1].set_xlabel("time (s)")
    ax[1].legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT / "tracking.png", dpi=140)
    plt.close(fig)

    # ---- plot 2: why smoothing matters for braking decisions ----------
    raw_rate = np.full(len(sc.t), np.nan)
    for k in range(1, len(sc.t)):
        if not np.isnan(sc.meas[k]) and not np.isnan(sc.meas[k - 1]):
            raw_rate[k] = (sc.meas[k] - sc.meas[k - 1]) / (sc.t[1] - sc.t[0])
    ttc_raw = np.array([time_to_collision(m, r) if not (np.isnan(m) or np.isnan(r)) else np.nan
                        for m, r in zip(sc.meas, raw_rate)])
    ttc_kf = np.array([time_to_collision(e[0], e[1]) for e in est])
    ttc_true = np.array([time_to_collision(a, b) for a, b in zip(sc.true_range, sc.true_rate)])
    fig, ax = plt.subplots(figsize=(10, 4.5))
    cap = 12.0
    ax.plot(sc.t, np.minimum(ttc_raw, cap), color="tab:gray", lw=0.8, label="from raw radar (differenced)")
    ax.plot(sc.t, np.minimum(ttc_true, cap), "k", lw=2, label="truth")
    ax.plot(sc.t, np.minimum(ttc_kf, cap), color="tab:blue", lw=1.8, label="from Kalman filter")
    ax.axhline(2.0, color="tab:red", ls="--", lw=1, label="example AEB trigger: TTC < 2 s")
    ax.set_ylim(0, cap)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("time to collision (s, capped at 12)")
    ax.set_title("TTC: differenced raw radar is unusable; the filter is smooth but lags the truth")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT / "ttc.png", dpi=140)
    plt.close(fig)

    raw_false = int(np.nansum(ttc_raw < 2.0))
    kf_false = int(np.nansum(ttc_kf < 2.0))
    true_hits = int(np.nansum(ttc_true < 2.0))
    print(f"Frames with TTC < 2 s:  truth {true_hits}  Kalman {kf_false}  raw {raw_false}")
    print(f"Saved plots to {OUT}")


if __name__ == "__main__":
    main()

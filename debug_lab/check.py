"""Symptom report for the buggy tracker. It prints WHAT is wrong, not WHY.

    PYTHONPATH=src python debug_lab/check.py

Your job: use the numbers below to find each bug in buggy_kalman.py,
fix it, and re-run until the BUGGY column matches the REFERENCE column.
Do not diff against kalman.py. That skips the lesson.
"""
import importlib.util
import pathlib

import numpy as np

import radar_tracker.kalman as good
from radar_tracker.sim import make_scene

def load(path):
    spec = importlib.util.spec_from_file_location("tracker_under_test", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def measure(mod, seeds=range(20)):
    ratio, nis, rej, ptrace = [], [], [], []
    for seed in seeds:
        sc = make_scene(seed=seed)
        dt = float(sc.t[1] - sc.t[0])
        first = float(np.median([m for m in sc.meas if not np.isnan(m)][:3]))
        kf = mod.KalmanCV(dt, 3.0, 1.0, np.array([first, 0.0]), np.diag([1.0, 100.0]))
        est, n, acc = [], [], []
        for z in sc.meas:
            est.append(kf.step(None if np.isnan(z) else float(z))[0, 0])
            if kf.last_nis is not None and kf.last_accepted:
                n.append(kf.last_nis)          # accepted updates only
            acc.append(kf.last_accepted)
        est = np.array(est)
        clean = ~sc.is_outlier & ~np.isnan(sc.meas)
        raw = np.sqrt(np.mean((sc.meas[clean] - sc.true_range[clean]) ** 2))
        ratio.append(np.sqrt(np.mean((est - sc.true_range) ** 2)) / raw)
        nis.append(np.mean(n))
        measured = ~np.isnan(sc.meas) & ~sc.is_outlier
        rej.append(100.0 * np.mean(~np.array(acc)[measured]))
        ptrace.append(np.trace(kf.P))
    return (np.mean(ratio), np.mean(nis), np.mean(rej), np.mean(ptrace))


names = ["range error / raw radar error (want < 1)",
         "mean NIS (want ~1)",
         "% of GOOD measurements rejected (want ~0)",
         "final trace(P) (want small and steady)"]
if __name__ == "__main__":
    g = measure(good)
    b = measure(load(pathlib.Path(__file__).with_name("buggy_kalman.py")))
    print(f"{'symptom':50s} {'REFERENCE':>10s} {'BUGGY':>10s}")
    for name, x, y in zip(names, g, b):
        print(f"{name:50s} {x:10.2f} {y:10.2f}")

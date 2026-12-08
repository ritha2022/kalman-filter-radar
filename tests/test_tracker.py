import numpy as np
import pytest

from radar_tracker import KalmanCV, time_to_collision, make_scene
from radar_tracker.run_demo import run, rmse


def make_kf(dt=0.05, sigma_a=2.0, sigma_z=1.0, x0=(50.0, 0.0)):
    return KalmanCV(dt, sigma_a, sigma_z, np.array(x0),
                    np.diag([sigma_z ** 2, 100.0]))


def test_converges_on_constant_velocity_target():
    rng = np.random.default_rng(1)
    kf = make_kf(x0=(50.0, 0.0))
    for k in range(1, 200):
        truth = 50.0 - 5.0 * 0.05 * k
        kf.step(truth + rng.normal(0, 1.0))
    assert kf.x[1, 0] == pytest.approx(-5.0, abs=0.6)      # speed inferred, never measured


def test_filter_beats_raw_radar():
    sc, est, _, _ = run()
    # Measured over 30 random scenes: filter error is ~0.59x raw radar error
    # (worst case 0.70x). Threshold 0.8 leaves margin without being vacuous.
    clean = ~sc.is_outlier & ~np.isnan(sc.meas)
    assert rmse(est[:, 0], sc.true_range) < 0.8 * rmse(sc.meas[clean], sc.true_range[clean])


def test_wrongly_small_process_noise_loses_to_raw_radar():
    """Documents the failure mode: Q too small -> filter lags a braking lead."""
    sc, est, _, _ = run(sigma_a=0.5)
    clean = ~sc.is_outlier & ~np.isnan(sc.meas)
    assert rmse(est[:, 0], sc.true_range) > rmse(sc.meas[clean], sc.true_range[clean])


def test_reacquires_track_after_gate_lockout():
    kf = make_kf()
    for _ in range(40):
        kf.step(50.0)
    for _ in range(12):                      # target really jumped to 70 m
        kf.step(70.0)
    assert kf.reacquisitions >= 1
    assert kf.x[0, 0] == pytest.approx(70.0, abs=2.0)


def test_dropped_frames_only_predict_and_uncertainty_grows():
    kf = make_kf()
    kf.step(50.0)
    p_before = kf.P[0, 0]
    kf.step(None)
    kf.step(None)
    assert kf.P[0, 0] > p_before
    assert kf.last_accepted is False


def test_outlier_is_rejected_by_gate():
    kf = make_kf()
    for _ in range(40):
        kf.step(50.0)
    x_before = kf.x.copy()
    kf.step(80.0)                                       # ghost target 30 m away
    assert kf.last_accepted is False
    assert abs(kf.x[0, 0] - x_before[0, 0]) < 1.0


def test_covariance_stays_symmetric_positive_definite():
    sc, *_ = run()
    kf = make_kf()
    for z in sc.meas:
        kf.step(None if np.isnan(z) else float(z))
        assert np.allclose(kf.P, kf.P.T, atol=1e-9)
        assert np.all(np.linalg.eigvalsh(kf.P) > 0)


def test_nis_is_statistically_consistent():
    """If Q and R are honest, mean NIS over accepted updates is near 1
    (1 degree of freedom: the measurement is range only)."""
    _, _, nis, accepted = run()
    m = float(np.mean(nis[accepted]))
    assert 0.6 < m < 1.6


def test_ttc_helper():
    assert time_to_collision(20.0, -10.0) == pytest.approx(2.0)
    assert time_to_collision(20.0, 3.0) == float("inf")
    assert time_to_collision(20.0, 0.0) == float("inf")


def test_scene_is_reproducible():
    a, b = make_scene(seed=3), make_scene(seed=3)
    assert np.array_equal(a.meas, b.meas, equal_nan=True)


def test_ghost_in_first_frame_does_not_ruin_the_track():
    """Seed 14 has a ghost as frame 0 (44 m vs true 60 m). Median initiation
    must keep the filter better than raw radar over the whole run."""
    sc, est, _, _ = run(seed=14)
    assert sc.is_outlier[0]
    clean = ~sc.is_outlier & ~np.isnan(sc.meas)
    assert rmse(est[:, 0], sc.true_range) < rmse(sc.meas[clean], sc.true_range[clean])
    assert abs(est[0, 0] - sc.true_range[0]) < 5.0

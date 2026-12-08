# radar-kalman-tracker

![tests](https://github.com/ritha2022/radar-kalman-tracker/actions/workflows/ci.yml/badge.svg)

A 1-D constant-velocity Kalman filter that tracks the distance to a lead car from a noisy radar. It handles the three things a real radar does to you: **noise**, **dropped frames** and **ghost targets**. NumPy plus a SecOC-style authentication layer, 23 tests, plots included.

This is simulated data, not a real radar. Its purpose is to show how a tracker is built, tuned and checked.

## Result

![tracking](docs/tracking.png)

The radar measures only range. The filter infers the speed (bottom plot) from how range changes.

| Metric (demo scene, seed 14) | Value |
|---|---|
| Frames / dropped / ghost targets | 210 / 13 / 4 |
| Range error, raw radar, ghosts removed | 1.01 m RMSE |
| Range error, Kalman filter | 0.69 m RMSE |
| Ghosts rejected by the gate | 4 of 4 |
| Mean NIS over accepted updates | 1.32 (ideal ~1) |

Over 30 random scenes the filter's range error is on average **0.62x** the raw radar's (best 0.47x, worst 0.76x).

## How it works

State `x = [range, range-rate]`. Each frame does two steps:

1. **Predict.** Move the state forward by `dt`; uncertainty `P` grows by `Q`.
2. **Update.** Compare the radar reading with the prediction (the *innovation*), compute the Kalman gain `K = P Hᵀ S⁻¹`, correct the state, shrink `P`.

Design decisions, and the problem each one prevents:

| Decision | Where in code | Problem it prevents |
|---|---|---|
| `sigma_a = 3.0 m/s²`, matching the hardest braking in the scene | `run_demo.run` | Too small: the filter lags the braking car and loses to raw radar (tested) |
| Mahalanobis gate (4 sigma) | `KalmanCV.update` | A ghost target dragging the estimate 15 m off |
| Re-acquire after 5 rejects in a row | `KalmanCV.update` | **Gate lock-out**: a lagging filter rejects every good measurement and never recovers |
| Median of first 3 frames to start the track | `run_demo.run` | A ghost in frame 0 starting the track in the wrong place |
| Joseph-form covariance update | `KalmanCV.update` | Valid for any gain (the simple form only for the optimal one) and keeps `P` symmetric. Measured: over 300,000 float32 frames of this 2-state filter both forms stayed valid and Joseph had about 3x less asymmetry; the benefit grows with more states and float32 |
| NIS check | tests | Silently wrong `Q` / `R`: if the filter is honest, mean NIS is ~1 |

## Security: protecting the tracker's output

The tracker's object list goes on a bus that, by itself, trusts every sender. `secoc.py` adds a **SecOC-style** layer: each message carries a freshness value and a truncated AES-128-CMAC, built the way AUTOSAR SecOC profile 1 does it (24-bit MAC, 8 freshness bits on the wire, MAC over Data ID | payload | full freshness).

```bash
PYTHONPATH=src python -m radar_tracker.secoc_demo
```

| Attack (attacker has the bus, not the key) | Bus with no authentication | SecOC-style receiver |
|---|---|---|
| Forged "road is clear" (80 m) | Accepted, acts on 80 m | Rejected: MAC mismatch |
| Replay of an old genuine frame | Accepted, acts on 60 m | Rejected: stale freshness |
| Genuine frame with the range changed | Accepted, acts on 70 m | Rejected: MAC mismatch |

All 42 genuine frames in the demo are accepted. AES-CMAC is checked against the RFC 4493 test vectors.

What this does **not** do, honestly: there is no key storage or HSM (the demo key is in the source), no secure resynchronisation after more than 128 lost frames (tested as a known limitation), and nothing stops an attacker from jamming the bus. A 24-bit MAC gives a blind forger a 1 in 16.8 million chance per attempt, which is why real systems limit attempts and monitor failures.

**Safety vs security:** E2E protection (CRC and alive counter) catches faults and stale data. It does not stop an attacker, who can compute a valid CRC. SecOC needs a secret key, which is what stops forgery.

## Honest limitations

- **The constant-velocity model lags during hard braking.** Speed error is 2.0 m/s in the demo scene. The speed estimate trails the truth by roughly a second while the lead car brakes.
- **Start-up transient.** The speed estimate swings by up to about 5 m/s in the first second, before it settles, because range-only measurements say nothing about speed until a few frames have passed. A real system would not use the speed in this window.
- **Time-to-collision from this filter is smooth but not accurate** (plot below): late early in the braking, early near the end. A real AEB needs an acceleration state.
- One target, 1-D, range-only. No data association, no angle, no real radar data.

![ttc](docs/ttc.png)

## Run it

```bash
pip install numpy matplotlib pytest
python -m pytest -q
PYTHONPATH=src python -m radar_tracker.run_demo      # prints numbers, writes docs/*.png
```

## Next steps

- [ ] Constant-acceleration model (3 states) and compare TTC.
- [ ] Extended Kalman filter with range + azimuth measurements.
- [ ] Multi-target tracking with nearest-neighbour association.
- [ ] Port the filter to C++ with fixed-size matrices (no heap).

## Debugging lab

`debug_lab/` holds a copy of the tracker with three planted bugs. See `debug_lab/README.md`.

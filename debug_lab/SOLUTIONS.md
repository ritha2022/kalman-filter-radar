# Solutions (try first!)

The bugs hide each other. The order they became visible while testing the lab was 2, then 3, then 1.

| # | Bug in `buggy_kalman.py` | First symptom | Why it hurts | Fix |
|---|---|---|---|---|
| 2 | The line `self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T` is missing after the measurement update | `trace(P)` is about 11,000 and growing | `P` only ever grows (predict adds `Q`), so the gain `K` drifts toward 1: the filter just copies the noisy radar. It reports huge uncertainty, so the gate also never rejects anything | Restore the covariance update |
| 3 | `if nis > self.gate:` | After fixing 2, about 13% of good measurements are rejected | `nis` is a squared distance but `gate` is in sigmas. Comparing them directly makes the gate 2 sigma (4 = 2²) instead of 4 sigma, so good data is thrown away | `if nis > self.gate ** 2:` |
| 1 | `self.Q = (g @ g.T) * sigma_a` | After fixing 2 and 3, mean NIS is about 1.7 instead of about 1.3 and range error is only 0.93x raw | Process noise needs the **variance** `sigma_a ** 2`. With `sigma_a = 3`, Q is 3 instead of 9, so the filter trusts its model too much and lags manoeuvres | `* sigma_a ** 2` |

Staged results from the real checker (ratio = range error / raw radar error):

| Fixed | ratio | mean NIS | % good rejected | trace(P) |
|---|---|---|---|---|
| none | 2.64 | 0.02 | 0.08 | 11185 |
| 2 | 1.13 | 0.90 | 13.04 | 1.12 |
| 2 and 3 | 0.93 | 1.74 | 0.20 | 0.25 |
| 1, 2 and 3 | 0.64 | 1.27 | 0.03 | 0.48 |

Interview version: "Three bugs masked each other. I read the symptoms as numbers, formed one hypothesis per number, fixed one thing at a time and re-measured, and added tests so they could not come back."

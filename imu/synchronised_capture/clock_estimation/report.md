# Experiment 4B — Adaptive IMU clock estimation

The **5-second rolling regression** delivered **0.284 ms P95** and **0.585 ms P99** one-step arrival prediction error on the held-out segment. The software PLL and Kalman filter improved P95 by **18 µs** and **13 µs**, respectively. The 5-second regression had the smallest maximum output interval error among the validation-selected adaptive settings at **8.2 µs**. [Comparison plot](comparison.png) · [All scores](scores.csv)

## Replay and scoring

This experiment replays only the 15-minute NUC capture. The target is the `CLOCK_REALTIME` timestamp of the USB read completing each `0x50` time packet. All 180,184 device timestamps follow an uninterrupted 5 ms cadence. The estimator can therefore forecast subsequent ticks using the known period and the last observed tick. The recorded time packet fields verify that cadence. [Capture characterisation](../report.md) · [Raw USB reads](../usb_reads.csv)

Each estimator predicts from previously completed USB reads. The replay scores every time packet completed in the current read before making any observation from that read available. If a read contains multiple time packets, only its latest time packet updates the estimator. The three reads with two complete time packets all occurred during validation.

The first 60 device seconds (12,000 packets) initialise the frequency and offset. Minutes 1–5 (48,000 packets) select each adaptive method's setting by lowest P95 absolute error, using P99 as the tie-breaker. Minutes 5–15 (120,184 packets) supply the test scores. Each causal estimator continues to update from earlier arrivals over the split boundaries. All six window lengths and all PLL and Kalman settings are recorded in the score table. [All scores](scores.csv)

## Held-out comparison

| Method and setting | P95 arrival error (ms) | P99 arrival error (ms) | RMS arrival error (ms) | Max output interval error (µs) |
| --- | ---: | ---: | ---: | ---: |
| A · Raw USB arrival timestamp | — | — | — | 3,709.2 |
| A · Previous USB arrival plus elapsed device ticks | 0.450 | 0.669 | 0.209 | 3,709.2 |
| B · Fixed fit initialised on first 60 s | 68.625 | 70.750 | 39.824 | 4.7 |
| B · Whole-capture fit, offline reference | 10.623 | 10.920 | 6.771 | 5.1 |
| C · Rolling offset, 1 s | 0.373 | 0.531 | 0.209 | 440.3 |
| D · Rolling regression, 5 s | 0.284 | 0.585 | 0.177 | 8.2 |
| E · Software PLL, 2 s time constant | 0.266 | 0.576 | 0.173 | 12.0 |
| F · Kalman, 10 ppm/√s frequency walk | 0.270 | 0.578 | 0.175 | 10.1 |

Arrival error is the observed USB arrival minus the predicted arrival. Output interval error is the absolute departure of successive output timestamps from 5 ms. Direct USB arrivals have interval statistics only because their timestamps become available on the current read. The whole-capture fit uses future observations and serves as an offline reference. All four selected adaptive methods produced strictly increasing timestamps in the test segment. [All scores](scores.csv)

C had the lowest selected adaptive P99 arrival error. Its once-per-second phase update occasionally shifted an output interval by up to 440 µs. At P99, the interval error was only 4.7 µs, so that percentile alone misses the update steps. D, E and F adjusted the frequency as well as the phase, with maximum interval errors from 8.2 to 12.0 µs at the selected settings. [Comparison plot](comparison.png)

## Rolling window sweep

| Window | Nominal samples | C validation P95 (ms) | C test P95 (ms) | D validation P95 (ms) | D test P95 (ms) | D max test interval error (µs) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 s | 200 | **0.289** | 0.373 | 0.308 | 0.265 | 64.2 |
| 2 s | 400 | 0.324 | 0.446 | 0.290 | 0.265 | 29.6 |
| 5 s | 1,000 | 0.444 | 0.734 | **0.278** | 0.284 | 8.2 |
| 10 s | 2,000 | 0.662 | 1.234 | 0.305 | 0.327 | 6.8 |
| 30 s | 6,000 | 1.486 | 3.133 | 0.477 | 0.603 | 6.2 |
| 60 s | 12,000 | 2.558 | 5.678 | 0.862 | 1.049 | 6.1 |

The 1 s and 2 s regression windows had slightly smaller P95 test errors than the validation-selected 5 s window, with larger variations in the predicted intervals. The 30 s and 60 s windows produced steadier intervals and tracked the changing phase less closely. At 60 s the P95 absolute one-second median residual was **0.937 ms** for D, up from **0.146 ms** at 5 s. The ranking reflects this capture and split. [All scores](scores.csv)

## Implementation and limits

- C holds frequency at the first-minute fit and recomputes the median phase offset once per device second over its trailing window. D refits both phase and frequency by least squares over the trailing window on each read.
- E is a two-state software PLL with time constants of 0.5, 1, 2, 5, 10 and 30 s. F is a two-state Kalman filter with the frequency driven by a random walk. Its sweep was 0.1, 0.3, 1, 3, 10 and 30 ppm/√s. The Kalman measurement scale was **354 µs**, estimated from the first minute using the median absolute deviation after centring within each second.
- The scores quantify prediction of USB arrivals. The capture has no independent physical sample-time reference, so these results do not establish absolute sensing latency or cross-sensor alignment accuracy.

Reproduce the scores and figure from the repository root with NumPy and Matplotlib installed.

```sh
python3 imu/compare_clock_estimators.py
```

[Replay script](../../compare_clock_estimators.py)

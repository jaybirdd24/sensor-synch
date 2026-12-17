# NUC IMU capture characterisation

The NUC (`fu-13`) recorded **180,184 complete cycles at 200.209 Hz** over 15 minutes on 17 December 2026, from 16:51:49 to 17:06:49 NZDT. There were zero detected frame or cycle integrity errors. The IMU clock gained **0.920 s** against the NUC’s PTP-disciplined realtime clock. A single linear correction left **12.42 ms** of absolute timestamp residual at P99 against USB arrival times. [Session log](session.jsonl) · [Timing plot](timing.png) · [Metrics](metrics.json)

## Packet integrity and USB arrival timing

Firmware `0x4706` streamed time (`0x50`), acceleration (`0x51`) and angular velocity (`0x52`) at 921,600 baud with `RSW = 0x0007`. All 540,552 frames passed the checksum and sequence checks. Every one of the 180,183 device timestamp increments was exactly 5 ms. The logger recorded 359,595 application reads carrying 5,946,072 payload bytes. [Raw USB reads](usb_reads.csv)

| Packet | Median host interval (ms) | P95 absolute error (ms) | P99 absolute error (ms) | Longest interval (ms) |
| --- | ---: | ---: | ---: | ---: |
| Time and acceleration | 4.997 | 0.474 | 1.538 | 10.648 |
| Gyroscope | 4.976 | 0.461 | 1.610 | 10.806 |

Interval error is the absolute difference from the nominal 5 ms period. The logger uses `CLOCK_MONOTONIC_RAW` after `read()` and assigns each frame the timestamp of the read containing its checksum byte. Time and acceleration always completed in the same read. Three pairs of consecutive time packets also shared a read, producing zero host interval even though the device timestamps advanced exactly 5 ms. [Packet intervals](packet_intervals.csv)

The time-to-gyro delivery span had a **1.948 ms median**, **2.791 ms P99** and **7.896 ms maximum**. Most cycles completed across two reads, typically 32 bytes followed by 1 byte. Only 660 cycles completed in one read. The nominal UART completion spacing from the first to the third frame is 0.239 ms at 8N1. The measured span describes delivery through the bridge and host stack. The physical sampling times of the accelerometer and gyro remain unmeasured. [Read batching](usb_read_batching.csv)

At the same IMU settings, the earlier two-minute Lenovo run (3D) had a similar median time-to-gyro span (1.941 ms) and a smaller P99 time-packet interval error (0.675 ms versus 1.538 ms here). The hosts and capture durations differed. [Experiments 2 and 3](../experiments_2_3/report.md)

## Device clock drift and host synchronization

The device timestamp advanced **900.915 s** over **899.995 s** on `CLOCK_REALTIME` between the first and last time packets. Least-squares fits gave **+1,024.6 ppm** versus `CLOCK_REALTIME` and **+1,046.7 ppm** versus `CLOCK_MONOTONIC_RAW`. Realtime fits over consecutive 30-second windows ranged from **+929 to +1,149 ppm**. After removing a single fitted line, the per-packet absolute realtime residual was **4.88 ms at the median**, **10.75 ms at P95** and **12.42 ms at P99**. The one-second median residual ranged from **−10.98 to +12.95 ms**, showing slow variation over the capture. [Timing plot](timing.png) · [Metrics](metrics.json)

| PTP link | Samples in lock (`s2`) | RMS offset (ns) | P95 absolute offset (ns) | Peak absolute offset (ns) |
| --- | ---: | ---: | ---: | ---: |
| Grandmaster to NIC hardware clock (`ptp4l`) | 899/899 | 55.8 | 105 | 153 |
| NIC hardware clock to system clock (`phc2sys`) | 899/899 | 51.4 | 98 | 177 |

PTP statistics use the daemon-reported samples whose journal monotonic timestamps fall within the serial capture. No USB read timestamp moved backwards on `CLOCK_REALTIME`. The largest change in the difference between realtime and monotonic was **143.4 µs** and reversed on the next read. The one-second medians of that difference spanned **0.385 µs** across the run. [ptp4l journal](ptp4l.jsonl) · [phc2sys journal](phc2sys.jsonl)

The PTP offsets describe the host’s clock chain. The IMU date fields were zero, and the capture contains no shared event with a known sensing time. Absolute IMU sensing latency and alignment to another sensor therefore remain unmeasured.

## Acceleration and gyro output

The axes below use the nominal WIT packet scaling of 16 g and 2,000 °/s per 32,768 signed counts. The capture includes neither a separate scale calibration nor a known reference orientation. Statistics use all 180,184 triplets, including the observed excursions. [WIT packet specification](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol#acceleration-output) · [Raw USB reads](usb_reads.csv)

| Channel | Mean | Standard deviation | Observed range |
| --- | ---: | ---: | ---: |
| Accel X (mg) | +9.39 | 0.71 | −15.14 to +40.53 |
| Accel Y (mg) | +9.61 | 1.23 | −14.16 to +34.67 |
| Accel Z (mg) | +999.24 | 0.70 | +968.75 to +1,026.37 |
| Gyro X (°/s) | +0.00076 | 0.0480 | −2.01 to +2.26 |
| Gyro Y (°/s) | +0.00039 | 0.0166 | −0.79 to +0.61 |
| Gyro Z (°/s) | −0.00007 | 0.1091 | −5.62 to +6.04 |

The mean acceleration magnitude was **0.99933 g**, with a standard deviation of **0.70 mg**. The reported temperature ranged from **23.50 to 24.16 °C**. All three gyro axes reported exactly zero in **86.8%** of cycles, and the P95 of the gyro vector magnitude was one output count (**0.061 °/s**). These values describe the reported, quantized output in this pose.

There were **448 cycles** with a gyro axis above **1 °/s** in magnitude and **47 cycles** with acceleration magnitude more than **10 mg** from its run median. The largest gyro reading was **+6.04 °/s on Z at 587.489 s**. The largest acceleration magnitude deviation was **−30.36 mg at 860.217 s**, followed one cycle later by **+28.11 mg**. The excursions contribute to the full-run standard deviations. Their cause cannot be identified from the capture. [Sensor output plot](motion.png)

## Adaptive clock estimation

Experiment 4B replays this capture chronologically and scores each prediction against the USB arrival before updating the estimator. The validation-selected 5-second rolling regression reached **0.284 ms P95** and **0.585 ms P99** arrival prediction error on the final ten minutes. [Experiment 4B report](clock_estimation/report.md)

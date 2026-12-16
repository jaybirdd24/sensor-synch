# Experiments 2 and 3 — IMU communication characterisation

Sensor firmware `0x4706` on the CH340 USB serial link of `flmobile9`, the Lenovo host used in Experiment 1. The new captures ran on 16 December 2026 from 16:43 to 17:11 NZDT. The arrival measurements describe this setup.

## Experiment 2 — Baud rate at 10 Hz

All seven packet types were enabled (`RSW = 0x025F`). Test 2A reuses the earlier five-minute capture. Each higher baud had to return its configured baud code and three consecutive, checksum-valid seven-packet cycles before its five-minute capture. The write commands took effect in the running configuration. [WIT standard protocol](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol)

| Test | Baud | Valid frames | Observed Hz | Time packet P99 jitter (ms) | Median cycle delivery span (ms) | Clock drift (ppm) | Result |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| [2A](../experiment_1_usb_reads.csv) | 9,600 | 21,020 | 10.010 | 0.793 | 49.114 | +967 | Baseline |
| [2B](2b_usb_reads.csv) | 115,200 | 21,021 | 10.010 | 1.048 | 5.836 | +1,014 | Passed |
| [2C](2c_usb_reads.csv) | 230,400 | 21,020 | 10.010 | 0.937 | 3.868 | +977 | Passed |
| [2D](2d_usb_reads.csv) | 460,800 | 21,021 | 10.009 | 1.107 | 2.887 | +939 | Passed |
| [2E](2e_usb_reads.csv) | 921,600 | 21,021 | 10.009 | 0.913 | 2.378 | +916 | Passed |

**921,600 baud** was the highest rate that passed the five-minute screen. All four higher bauds passed, with zero detected interior frame corruption or missing cycles. Passing required valid in-order frames throughout the interior of the capture, the expected device time increments, and a cadence within 1% of 10 Hz.

The median first-to-last completion span fell from **49.114 ms** at 9,600 baud to **2.378 ms** at 921,600 baud. Across all five settings, the time-packet P99 interval error stayed between **0.793 and 1.107 ms**, with no consistent improvement as baud increased. Baud strongly affected the time to deliver a burst. Separating the sources of the remaining cycle-to-cycle jitter would require timing measurements at the UART or USB bus.

### Inter-packet delivery and read batching

The table shows median milliseconds between completion of adjacent packets in the application. A zero means both frames completed in the same serial read. `59→50` crosses from one output cycle to the next.

| Test | `50→51` | `51→52` | `52→53` | `53→54` | `54→56` | `56→59` | `59→50` |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2A | 0.000 | 33.301 | 0.000 | 0.000 | 15.815 | 0.000 | 50.789 |
| 2B | 0.000 | 2.742 | 0.000 | 0.000 | 3.094 | 0.000 | 94.064 |
| 2C | 0.000 | 1.347 | 0.000 | 0.000 | 2.519 | 0.000 | 96.036 |
| 2D | 0.000 | 0.586 | 0.000 | 0.000 | 2.301 | 0.000 | 97.020 |
| 2E | 0.000 | 0.292 | 0.000 | 0.000 | 2.094 | 0.000 | 97.529 |

| Test | Common read sizes and counts | Reads containing completions within each full cycle | Frames sharing a read |
| --- | --- | --- | ---: |
| 2A | 32 B × 6,006, 13 B × 3,002, 11 B × 1 | 3 × 3,002 | 100.00% |
| 2B | 32 B × 6,006, 13 B × 3,003 | 3 × 3,003 | 100.00% |
| 2C | 32 B × 6,002, 13 B × 3,002, 64 B × 2, max 64 B | 2 × 2, 3 × 3,000 | 100.00% |
| 2D | 32 B × 5,272, 13 B × 3,003, 64 B × 367 | 2 × 367, 3 × 2,636 | 100.00% |
| 2E | 32 B × 5,424, 13 B × 3,003, 64 B × 291 | 2 × 291, 3 × 2,712 | 100.00% |
| 3A | 1 B × 1,201, 32 B × 1,201 | 2 × 1,201 | 66.67% |
| 3B | 1 B × 6,006, 32 B × 6,006 | 2 × 6,006 | 66.67% |
| 3C | 1 B × 12,010, 32 B × 12,010, 33 B × 1 | 1 × 1, 2 × 12,010 | 66.67% |
| 3D | 32 B × 24,020, 1 B × 24,019, 33 B × 2 | 1 × 1, 2 × 24,020 | 66.67% |

The CH340 bulk-IN endpoint advertises a 32-byte maximum packet size. A single application read can contain bytes from several USB transactions. Read boundaries show the combined effect of the bridge, USB transfers, Linux buffering, and process scheduling.

At 8N1, one seven-frame cycle has 770 UART bits. The calculated wire time falls from 80.208 ms at 9,600 baud to 0.836 ms at 921,600 baud. The first application timestamp can already include several frames from that cycle. The host completion span therefore measures delivery of the burst after its first reported frame has reached the application.

## Experiment 3 — Output rate with time, acceleration and angular velocity

Only `0x50`, `0x51` and `0x52` were enabled (`RSW = 0x0007`). The configured rates were checked by register readback. Each completed run captured 120 seconds for the drift comparison.

| Test | Configured / observed Hz | Complete triplets | Device step (ms) × count | Time packet P99 jitter (ms) | Median time-to-gyro delivery (ms) | Drift raw / adjusted (ppm) |
| --- | ---: | ---: | --- | ---: | ---: | ---: |
| [3A](3a_usb_reads.csv) | 10 / 10.009 | 1,201 | 100 × 1,200 | 0.867 | 1.906 | +930 / +913 |
| [3B](3b_usb_reads.csv) | 50 / 50.049 | 6,006 | 20 × 6,005 | 0.835 | 1.917 | +978 / +961 |
| [3C](3c_usb_reads.csv) | 100 / 100.098 | 12,011 | 10 × 12,010 | 0.747 | 1.930 | +974 / +957 |
| [3D](3d_usb_reads.csv) | 200 / 200.185 | 24,021 | 5 × 24,021 | 0.675 | 1.941 | +924 / +908 |

The highest clean output rate was **200 Hz at 921,600 baud**. It delivered 24,021 complete time/acceleration/gyro triplets with zero interior integrity errors and a 5 ms device timestamp step. This establishes transport and timestamp cadence on the tested host. Lidar alignment and physical sampling cadence remain unverified.

The IMU clock ran **+924 to +978 ppm** fast across the four output rates, within **43 ppm** of the +967 ppm baseline. There was no monotonic relationship between configured output rate and the fitted drift in these runs.

| Test | Raw clock drift (ppm) | Range across 30 s blocks (ppm) | IMU lead at end (ms) | Difference from 2A (ppm) |
| --- | ---: | ---: | ---: | ---: |
| 3A | +930 | +921 to +938 | 111.5 | -37 |
| 3B | +978 | +947 to +998 | 116.4 | +11 |
| 3C | +974 | +941 to +1,012 | 117.1 | +7 |
| 3D | +924 | +903 to +964 | 111.1 | -42 |

## Measurement method

The logger timestamped each `read()` completion with `CLOCK_MONOTONIC_RAW` and `CLOCK_MONOTONIC`. A frame took the timestamp of the read containing its checksum byte. Arrival jitter is the absolute error of a same-type interval against the configured period. Cycle delivery spans cover the first and last frame completion in each complete cycle.

Integrity analysis checks the 11-byte frame checksum, packet order and time-packet increments. Partial frames at capture boundaries are counted separately. A whole missing cycle is detectable from the device time sequence when it leaves a gap. Clock drift is the least-squares slope of elapsed device time versus elapsed host time. The raw clock is the primary comparison and Linux `CLOCK_MONOTONIC` provides the NTP-adjusted comparison.

After the sweep, register readback and a streaming check confirmed the baseline settings at **9,600 baud**, **10 Hz**, and all seven packet types (`0x025F`, `0x0006`, `0x0002`).

[Summary CSV](summary.csv) · [Packet interval CSV](packet_intervals.csv) · [USB read batching CSV](usb_read_batching.csv) · [Session log](session.jsonl) · [Timing comparison](timing.png)

[Capture script](../run_characterisation.py) · [Analysis script](../analyze_characterisation.py)

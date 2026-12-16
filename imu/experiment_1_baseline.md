# Experiment 1 — IMU communication baseline

The WIT-format IMU streamed seven packet types at **9,600 baud** and **10.010 cycles/s** over USB. The five-minute run took place on the Lenovo LOQ 15AHP10 host `flmobile9` on 16 December 2026, 14:20:59–14:25:59 NZDT. A NUC capture is still needed for NUC-specific USB arrival timing.

## USB and device settings

Linux enumerated a QinHeng CH340 adapter (`1a86:7523`). The `ch341` driver attached it as `/dev/ttyUSB0` at 14:17:01 NZDT. The stable path was `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`. Kernel messages came from `journalctl -k` because `sudo dmesg` required interactive authentication. The working serial framing was 8N1.

The register reads confirmed 9,600 baud (`BAUD = 0x0002`), 10 Hz (`RRATE = 0x0006`) and seven enabled packet types (`RSW = 0x025F`). Bit 0 enables the `0x50` time packet. [WIT standard protocol](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol)

The passive capture finished before register reads were sent. Each `0x5F` response contains four little-endian register words, beginning at the requested address. [WIT SDK register-read format](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/sdk/python_sdk-quick-start)

| Register | Read command | Response | First word |
| --- | --- | --- | --- |
| RSW | `ff aa 27 02 00` | `55 5f 5f 02 06 00 02 00 00 00 1d` | `0x025f` |
| RRATE | `ff aa 27 03 00` | `55 5f 06 00 02 00 00 00 00 00 bc` | `0x0006` |
| BAUD | `ff aa 27 04 00` | `55 5f 02 00 00 00 00 00 00 00 b6` | `0x0002` |
| VERSION | `ff aa 27 2e 00` | `55 5f 06 47 0a 00 00 00 00 00 0b` | `0x4706` |

## Measurement packets and arrival timing

The capture contained **21,020 checksum-valid frames** and **3,002 complete seven-packet cycles** across 9,009 USB serial reads. After the first nine bytes of a partial frame, the rest of the capture decoded into valid frames. [Raw USB reads](experiment_1_usb_reads.csv)

| Type | Payload | Frames | Median interval (ms) | P99 absolute deviation from 100 ms (ms) |
| --- | --- | ---: | ---: | ---: |
| `0x50` | Internal time | 3,002 | 99.902 | 0.793 |
| `0x51` | Acceleration | 3,003 | 99.902 | 0.800 |
| `0x52` | Angular velocity | 3,003 | 99.902 | 0.807 |
| `0x53` | Euler angles | 3,003 | 99.902 | 0.807 |
| `0x54` | Magnetic field | 3,003 | 99.902 | 0.807 |
| `0x56` | Barometric pressure and altitude | 3,003 | 99.915 | 0.845 |
| `0x59` | Orientation quaternion | 3,003 | 99.915 | 0.837 |

Successive time packets arrived **99.902 ms** apart at the median, with a **98.804–101.417 ms** range and **0.251 ms** standard deviation. The absolute deviation from the nominal 100 ms interval was **0.595 ms at P95** and **1.417 ms at maximum**.

The logger timestamped each serial read with Linux `CLOCK_MONOTONIC_RAW` immediately after `read()` returned. A frame took the timestamp of the read containing its final byte. Multiple frames sometimes completed in one read and share a timestamp. The table compares consecutive frames of the same type and describes timing at the host application.

## Internal clock

- **Timestamp resolution.** The `0x50` packet encodes timestamps in 1 ms units. All 3,001 observed steps were exactly 100 ms at the current output rate, crossing five minute boundaries. [WIT time packet format](https://wit-motion.gitbook.io/witmotion-sdk/wit-standard-protocol/wit-standard-communication-protocol)
- **Continuity.** The time of day advanced from `00:03:58.400` to `00:08:58.500`. Year, month and day were zero throughout, so this capture provides a relative timebase. There were zero repeated timestamps, backwards steps or gaps in the device time sequence.
- **Drift.** Over 299.811 s of host time, the reported IMU time advanced 300.100 s and gained **288.7 ms**. A least-squares fit put the IMU clock at **+967 ppm** versus `CLOCK_MONOTONIC_RAW`. Minute-window fits ranged from **+938 to +1,026 ppm**. The same comparison against the host's NTP-adjusted `CLOCK_MONOTONIC` gave **+956 ppm**. [Timing plot](experiment_1_timing.png)

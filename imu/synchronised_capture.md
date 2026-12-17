# Stationary IMU capture on the NUC

Keep the IMU stationary and connected to the NUC by USB. The runner configures **921,600 baud**, **200 Hz** and **`RSW = 0x0007`** for time (`0x50`), acceleration (`0x51`) and gyroscope (`0x52`). It verifies register readback and checksum-valid packet cycles before capturing and restores the starting settings when it finishes.

## Before capture

Check both services and inspect their latest timing messages on the NUC.

```sh
systemctl status ptp4l phc2sys
journalctl -b -u ptp4l -n 20
journalctl -b -u phc2sys -n 20
```

Confirm `ptp4l` is following the intended GNSS grandmaster with hardware timestamping and `phc2sys` is disciplining `CLOCK_REALTIME` from that PHC with the correct UTC offset. Look for stable offsets and servo lock (`s2` or `s3` in per-sample logs). [ptp4l documentation](https://www.linuxptp.org/documentation/ptp4l/) · [phc2sys documentation](https://www.linuxptp.org/documentation/phc2sys/)

Run with Python 3.10 or newer and `pyserial` installed. The capture user needs access to the USB serial port and both system service journals. From the repository root, run a 15-second check and inspect its session and timing metrics before starting the hour-long capture. Each run expects a new output directory. Use `--port` if the USB device has a different persistent path.

```sh
python3 imu/run_characterisation.py --duration 15 --output imu/synchronised_preflight
python3 imu/analyze_characterisation.py --directory imu/synchronised_preflight

python3 imu/run_characterisation.py
python3 imu/analyze_characterisation.py
```

## Capture and analysis files

- `usb_reads.csv` records the raw bytes and three timestamps taken immediately after each USB serial read. `host_monotonic_raw_ns` measures uncorrected elapsed time, `host_monotonic_ns` measures frequency-corrected elapsed time, and `host_realtime_ns` records absolute Unix time from the system clock. Each decoded frame uses the read containing its checksum byte as its arrival timestamp. The IMU time packet can have an unset date, in which case it provides elapsed device time.
- The runner saves service status and the latest 20 journal entries before the capture. Journald records the service logs during the capture, and the runner exports `ptp4l.jsonl` and `phc2sys.jsonl` from those journal positions when the capture ends, including on Ctrl-C or SIGTERM. `session.jsonl` records configuration, progress, capture boundaries and export results.
- In `metrics.json`, `ptp.ptp4l` reports the PHC offset to the grandmaster and `ptp.phc2sys` reports the system-clock offset to the PHC. Both use journal entries stamped inside the serial capture window on `CLOCK_MONOTONIC`. When a daemon logs aggregate windows, the analysis reports their published RMS and peak values. A reported window can include samples from before the capture began.
- `metrics.json` also reports first and last realtime timestamps, backward realtime reads, and the largest change in the realtime-minus-monotonic difference between consecutive reads. Inspect those values and the servo logs before interpreting the realtime drift fit.

The earlier **55.94 ns RMS** result describes the grandmaster-to-PHC link after the first 30 seconds of the router capture. Use the simultaneous `phc2sys` results to quantify the separate PHC-to-system-clock link. [Earlier PTP report](../ptp_report/summary.csv)

To reanalyze the earlier two-clock captures, pass `--directory imu/experiments_2_3` to the analysis script. Use `--output` to write the tables to a separate directory.

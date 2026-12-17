# NUC PTP Setup

## 1. Check network interface and hardware support

Identify the active network interface.

```bash
ip -br addr
```

Verify hardware timestamping and PTP hardware clock support.

```bash
ethtool -T enp129s0
```

## 2. Check competing clock services

Identify active time synchronisation services.

```bash
systemctl is-active chrony systemd-timesyncd ntp ntpsec
```

Stop any active competing service (in our case, systemd-timesyncd).

```bash
sudo systemctl stop systemd-timesyncd
```

## 3. Start PTP synchronisation (Terminal 1)

Synchronise the NUC hardware clock to the Beagle grandmaster.

```bash
sudo ptp4l -i enp129s0 -H -s -m
```

## 4. Synchronise Linux system clock (Terminal 2)

Synchronise `CLOCK_REALTIME` to the NUC hardware clock.

```bash
sudo phc2sys -s enp129s0 -c CLOCK_REALTIME -w -m
```

## 5. Verify synchronisation (Terminal 3)

Check grandmaster presence, identity and clock offset.

```bash
sudo pmc -u -b 0 'GET TIME_STATUS_NP'
```

Verify UTC offset, timescale and traceability.

```bash
sudo pmc -u -b 0 'GET TIME_PROPERTIES_DATA_SET'
```

Check the current system time in UTC.

```bash
date -u
```

### Expected results

| Parameter | Expected value |
| --- | --- |
| `ptp4l` port state | `SLAVE` |
| `ptp4l` servo state | `s2` |
| `phc2sys` servo state | `s2` |
| `gmPresent` | `true` |
| `master_offset` | Below 1000 ns |
| `currentUtcOffset` | `37` |
| `currentUtcOffsetValid` | `1` |
| `ptpTimescale` | `1` |
| `timeTraceable` | `1` |
| `frequencyTraceable` | `1` |
| `timeSource` | `0x20` (GPS) |

## 6. Identify IMU

Locate the USB serial device using its persistent path.

```bash
ls -l /dev/serial/by-id/
```

## 7. Shutdown after testing

Stop both `ptp4l` and `phc2sys` using **Ctrl+C**, then restore the original time synchronisation service.

```bash
sudo systemctl start systemd-timesyncd
```

> **Note:** This setup is temporary and requires restarting both LinuxPTP processes after reboot.

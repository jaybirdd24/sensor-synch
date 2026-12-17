#!/usr/bin/env python3
"""Capture a stationary WIT IMU and its host's LinuxPTP journals."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import time
from datetime import datetime

BAUD_CODES = {9600: 2, 115200: 6, 230400: 7, 460800: 8, 921600: 9}
RATE_CODES = {10: 6, 50: 8, 100: 9, 200: 11}
BASELINE = (0x025F, RATE_CODES[10], BAUD_CODES[9600])
CAPTURE_BAUD = 921600
CAPTURE_HZ = 200
CAPTURE_MASK = 0x0007
CAPTURE_DIRECTORY = Path('imu/synchronised_capture')
PTP_SERVICES = ('ptp4l', 'phc2sys')
FRAME_SIZE = 11
CLOCK_RAW = time.CLOCK_MONOTONIC_RAW


def packet_types(mask):
    return tuple(0x50 + bit for bit in range(11) if mask & (1 << bit))


def frames(stream):
    """Yield the byte offset and bytes of each checksum-valid WIT frame."""
    offset = 0
    while offset + FRAME_SIZE <= len(stream):
        offset = stream.find(b'\x55', offset)
        if offset < 0 or offset + FRAME_SIZE > len(stream):
            return
        frame = stream[offset:offset + FRAME_SIZE]
        if (0x50 <= frame[1] <= 0x5A or frame[1] == 0x5F) and sum(frame[:10]) % 256 == frame[10]:
            yield offset, frame
            offset += FRAME_SIZE
        else:
            offset += 1


def receive(port, timeout):
    if select.select([port], [], [], timeout)[0]:
        chunk = os.read(port.fileno(), 4096)
        raw_ns = time.clock_gettime_ns(CLOCK_RAW)
        host_ns = time.monotonic_ns()
        realtime_ns = time.time_ns()
        if not chunk:
            raise OSError('USB serial endpoint closed')
        return raw_ns, host_ns, realtime_ns, chunk
    return None


def read_for(port, seconds):
    stream = bytearray()
    stop = time.monotonic() + seconds
    while (remaining := stop - time.monotonic()) > 0:
        result = receive(port, remaining)
        if result is not None:
            _, _, _, chunk = result
            stream.extend(chunk)
    return stream


def send(port, register, value):
    port.write(struct.pack('<BBBH', 0xFF, 0xAA, register, value))
    port.flush()


def read_registers(port, address):
    port.reset_input_buffer()
    send(port, 0x27, address)
    timeout = time.monotonic() + 0.8
    stream = bytearray()
    while (remaining := timeout - time.monotonic()) > 0:
        result = receive(port, remaining)
        if result is not None:
            _, _, _, chunk = result
            stream.extend(chunk)
            for _, frame in frames(stream):
                if frame[1] == 0x5F:
                    return struct.unpack('<4H', frame[2:10])
    raise TimeoutError(f'No register 0x{address:02X} reply at {port.baudrate:,} baud')


def settings(port):
    return read_registers(port, 0x02)[:3]


def set_register(port, address, value):
    send(port, 0x69, 0xB588)
    time.sleep(0.075)
    send(port, address, value)
    time.sleep(0.075)


def select_baud(port, baud):
    port.baudrate = baud
    port.reset_input_buffer()


def clock_ms(frame):
    hour, minute, second = frame[5:8]
    millis = int.from_bytes(frame[8:10], 'little')
    return ((hour * 60 + minute) * 60 + second) * 1000 + millis


def valid_cycles(port, mask, minimum):
    port.reset_input_buffer()
    observed = [frame[1] for _, frame in frames(read_for(port, 0.65))]
    expected = packet_types(mask)
    if not observed or expected[0] not in observed:
        return False
    offset = observed.index(expected[0])
    return tuple(observed[offset:offset + len(expected) * minimum]) == expected * minimum


def find_link(port, *preferred):
    for baud in dict.fromkeys((*preferred, *BAUD_CODES)):
        select_baud(port, baud)
        if not any(frame[1] != 0x5F for _, frame in frames(read_for(port, 0.4))):
            continue
        try:
            current = settings(port)
        except TimeoutError:
            continue
        if current[2] == BAUD_CODES[baud]:
            return current
    raise RuntimeError('Could not reacquire a checksum-valid, register-confirmed serial link')


def change_baud(port, baud):
    if baud != port.baudrate:
        set_register(port, 0x04, BAUD_CODES[baud])
        select_baud(port, baud)
        if settings(port)[2] != BAUD_CODES[baud]:
            raise RuntimeError(f'Baud register did not confirm {baud:,} baud')


def capture(port, path, seconds, report):
    reads = received = 0
    with path.open('x', newline='') as output:
        writer = csv.writer(output)
        writer.writerow(('host_monotonic_raw_ns', 'host_monotonic_ns', 'host_realtime_ns', 'bytes_hex'))
        port.reset_input_buffer()
        start_ns = time.monotonic_ns()
        start = start_ns / 1e9
        stop = start + seconds
        last_rx = start
        next_report = start + 60
        while (remaining := stop - time.monotonic()) > 0:
            result = receive(port, min(remaining, 0.25))
            now = time.monotonic()
            if result is not None:
                raw_ns, host_ns, realtime_ns, data = result
                writer.writerow((raw_ns, host_ns, realtime_ns, data.hex()))
                reads += 1
                received += len(data)
                last_rx = now
            if now - last_rx > 3:
                raise TimeoutError('Serial stream stopped for over three seconds')
            if now >= next_report and now < stop:
                output.flush()
                report('progress', elapsed_s=round(now - start), reads=reads, received_bytes=received)
                next_report += 60
        end_ns = time.monotonic_ns()
    return dict(elapsed_s=(end_ns - start_ns) / 1e9, reads=reads, received_bytes=received,
                start_monotonic_ns=start_ns, end_monotonic_ns=end_ns)


def screen_capture(path, mask, hz):
    data = bytearray()
    first_ns = last_ns = None
    with path.open(newline='') as capture_file:
        for row in csv.DictReader(capture_file):
            data.extend(bytes.fromhex(row['bytes_hex']))
            last_ns = int(row['host_monotonic_raw_ns'])
            if first_ns is None:
                first_ns = last_ns
    expected = packet_types(mask)
    count = order_errors = skipped = time_frames = missing = phase = 0
    previous_offset = previous_clock = None
    for offset, frame in frames(data):
        kind = frame[1]
        if previous_offset is None:
            phase = expected.index(kind) if kind in expected else 0
        else:
            skipped += offset - previous_offset - FRAME_SIZE
        order_errors += kind != expected[(count + phase) % len(expected)]
        count += 1
        previous_offset = offset
        if kind == 0x50:
            device_clock = clock_ms(frame)
            if previous_clock is not None:
                missing += (device_clock - previous_clock) % 86_400_000 != 1000 // hz
            previous_clock = device_clock
            time_frames += 1
    if not count:
        return dict(reliable=False, frames=0, reason='no valid frames')
    rate = (time_frames - 1) * 1e9 / (last_ns - first_ns) if time_frames > 1 and last_ns > first_ns else 0
    reliable = not (order_errors or skipped or missing) and abs(rate - hz) <= hz * 0.01
    return dict(reliable=reliable, frames=count, interior_skipped_bytes=skipped,
                order_errors=order_errors, irregular_time_steps=missing, approx_hz=rate)


def run(port, output, duration, report):
    initial = find_link(port, port.baudrate, CAPTURE_BAUD)
    initial_baud = port.baudrate
    version = read_registers(port, 0x2E)[0]
    report('initial', baud=initial_baud, settings=initial, firmware_version=version, host=socket.gethostname())
    if version != 0x4706:
        raise RuntimeError('Connected unit firmware differs from the verified WIT IMU firmware')

    case = 'synchronised'
    path = output / 'usb_reads.csv'
    expected = (CAPTURE_MASK, RATE_CODES[CAPTURE_HZ], BAUD_CODES[CAPTURE_BAUD])
    try:
        change_baud(port, CAPTURE_BAUD)
        if initial[0] != expected[0]:
            set_register(port, 0x02, expected[0])
        if initial[1] != expected[1]:
            set_register(port, 0x03, expected[1])
        if settings(port) != expected:
            raise RuntimeError(f'Capture register readback did not match {expected}')
        if not valid_cycles(port, CAPTURE_MASK, minimum=3):
            raise RuntimeError('Expected three consecutive checksum-valid time, acceleration and gyroscope cycles')
        report('start', case=case, baud=CAPTURE_BAUD, rate_hz=CAPTURE_HZ, mask=CAPTURE_MASK,
               target_s=duration, file=path.name)

        def progress(event, **details):
            report(event, case=case, **details)

        stats = capture(port, path, duration, progress)
        after = settings(port)
        verdict = screen_capture(path, CAPTURE_MASK, CAPTURE_HZ)
        if after != expected:
            verdict['reliable'] = False
        report('complete', case=case, **stats, **verdict, final_settings=after)
    finally:
        current = find_link(port, port.baudrate, initial_baud, CAPTURE_BAUD)
        if current[1] != initial[1]:
            set_register(port, 0x03, initial[1])
        if current[0] != initial[0]:
            set_register(port, 0x02, initial[0])
        change_baud(port, initial_baud)
        restored = settings(port)
        if restored != initial or not valid_cycles(port, initial[0], minimum=3):
            raise RuntimeError(f'Configuration restoration failed, active settings {restored}, expected {initial}')
        report('restored', baud=port.baudrate, settings=restored)


def journal_command(service):
    return ['journalctl', '--boot', '--no-pager', '--quiet', '--output=json', '--unit', f'{service}.service']


def check_ptp(output, report):
    cursors = {}
    for service in PTP_SERVICES:
        status = subprocess.run(['systemctl', '--no-pager', '--full', 'status', f'{service}.service'],
                                capture_output=True, text=True, timeout=10)
        status_path = output / f'{service}_status.txt'
        status_path.write_text(status.stdout + status.stderr)
        recent = subprocess.run([*journal_command(service), '--lines=20'],
                                capture_output=True, text=True, timeout=10)
        recent_path = output / f'{service}_recent.jsonl'
        recent_path.write_text(recent.stdout)
        entries = recent.stdout.splitlines()
        if status.returncode == 0 and recent.returncode == 0 and entries:
            cursors[service] = json.loads(entries[-1])['__CURSOR']
        report('ptp_preflight', service=service, active=status.returncode == 0, journal_entries=len(entries),
               status_file=status_path.name, journal_file=recent_path.name, journal_error=recent.stderr.strip())
    if len(cursors) != len(PTP_SERVICES):
        raise RuntimeError('Both PTP services must be active and have readable journal entries on this boot')
    return cursors


def export_ptp(output, cursors, report):
    failed = []
    for service, cursor in cursors.items():
        path = output / f'{service}.jsonl'
        partial = path.with_suffix('.jsonl.partial')
        try:
            with partial.open('x') as log:
                subprocess.run([*journal_command(service), '--after-cursor', cursor],
                               stdout=log, stderr=subprocess.PIPE, text=True, timeout=30, check=True)
            partial.rename(path)
        except (OSError, subprocess.SubprocessError) as error:
            failed.append(service)
            detail = error.stderr if isinstance(error, subprocess.CalledProcessError) else str(error)
            report('ptp_export_failed', service=service, file=partial.name, error=detail)
        else:
            report('ptp_exported', service=service, file=path.name)
    return failed


def stop_run(signum, _):
    raise KeyboardInterrupt(f'Received signal {signum}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--output', type=Path, default=CAPTURE_DIRECTORY, help='new capture directory')
    parser.add_argument('--duration', type=float, default=3600, help='capture duration in seconds (default: 3600)')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('--duration must be finite and positive')

    import serial

    signal.signal(signal.SIGTERM, stop_run)
    args.output.mkdir()
    with (args.output / 'session.jsonl').open('x', buffering=1) as log:
        def report(event, **details):
            record = json.dumps(dict(time=datetime.now().astimezone().isoformat(), event=event, **details))
            print(record, file=log)
            print(record, flush=True)

        cursors = check_ptp(args.output, report)
        with serial.Serial(args.port, baudrate=9600, timeout=0, write_timeout=1, exclusive=True) as port:
            try:
                run(port, args.output, args.duration, report)
            finally:
                failed = export_ptp(args.output, cursors, report)
        if failed:
            raise RuntimeError(f'Could not export PTP journals for {", ".join(failed)}')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Run the WIT IMU baud and output-rate experiments on a Linux serial port."""

import argparse
import csv
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import time
from datetime import datetime

BAUD_CODES = {9600: 2, 115200: 6, 230400: 7, 460800: 8, 921600: 9}
RATE_CODES = {10: 6, 50: 8, 100: 9, 200: 11}
BASELINE = (0x025F, RATE_CODES[10], BAUD_CODES[9600])
FAST_MASK = 0x0007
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
        if not chunk:
            raise OSError('USB serial endpoint closed')
        return raw_ns, host_ns, chunk
    return None


def read_for(port, seconds):
    stream = bytearray()
    stop = time.monotonic() + seconds
    while (remaining := stop - time.monotonic()) > 0:
        result = receive(port, remaining)
        if result is not None:
            stream.extend(result[2])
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
            stream.extend(result[2])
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
    previous = port.baudrate
    before = settings(port)
    if baud != previous:
        set_register(port, 0x04, BAUD_CODES[baud])
        select_baud(port, baud)
    expected = (*before[:2], BAUD_CODES[baud])
    try:
        confirmed = settings(port) == expected and valid_cycles(port, expected[0], minimum=3)
    except TimeoutError:
        confirmed = False
    if confirmed:
        return True, expected
    recovered = find_link(port, previous, baud)
    if port.baudrate != previous:
        set_register(port, 0x04, BAUD_CODES[previous])
        select_baud(port, previous)
        recovered = settings(port)
    if recovered != before:
        raise RuntimeError(f'Recovered configuration {recovered} differs from {before}')
    return False, recovered


def capture(port, path, seconds, report):
    reads = received = 0
    with path.open('x', newline='') as output:
        writer = csv.writer(output)
        writer.writerow(('host_monotonic_raw_ns', 'host_monotonic_ns', 'bytes_hex'))
        port.reset_input_buffer()
        start = time.monotonic()
        stop = start + seconds
        last_rx = start
        next_report = start + 60
        while (remaining := stop - time.monotonic()) > 0:
            result = receive(port, min(remaining, 0.25))
            now = time.monotonic()
            if result is not None:
                raw_ns, host_ns, data = result
                writer.writerow((raw_ns, host_ns, data.hex()))
                reads += 1
                received += len(data)
                last_rx = now
            if now - last_rx > 3:
                raise TimeoutError('Serial stream stopped for over three seconds')
            if now >= next_report and now < stop:
                output.flush()
                report('progress', elapsed_s=round(now - start), reads=reads, received_bytes=received)
                next_report += 60
    return dict(elapsed_s=time.monotonic() - start, reads=reads, received_bytes=received)


def screen_capture(path, mask, hz):
    data = bytearray()
    first_ns = last_ns = None
    with path.open(newline='') as capture_file:
        for row in csv.DictReader(capture_file):
            data.extend(bytes.fromhex(row['bytes_hex']))
            last_ns = int(row['host_monotonic_raw_ns'])
            if first_ns is None:
                first_ns = last_ns
    decoded = list(frames(data))
    expected = packet_types(mask)
    if not decoded:
        return dict(reliable=False, frames=0, reason='no valid frames')
    start_type = decoded[0][1][1]
    phase = expected.index(start_type) if start_type in expected else 0
    order_errors = sum(frame[1] != expected[(index + phase) % len(expected)]
                       for index, (_, frame) in enumerate(decoded))
    skipped = decoded[-1][0] - decoded[0][0] - (len(decoded) - 1) * FRAME_SIZE
    times = [clock_ms(frame) for _, frame in decoded if frame[1] == 0x50]
    missing = sum((end - start) % 86_400_000 != 1000 // hz for start, end in zip(times, times[1:]))
    rate = (len(times) - 1) * 1e9 / (last_ns - first_ns) if len(times) > 1 and last_ns > first_ns else 0
    reliable = not (order_errors or skipped or missing) and abs(rate - hz) <= hz * 0.01
    return dict(reliable=reliable, frames=len(decoded), interior_skipped_bytes=skipped,
                order_errors=order_errors, irregular_time_steps=missing, approx_hz=rate)


def run(port, output, rate_seconds, report):
    initial = settings(port)
    version = read_registers(port, 0x2E)[0]
    report('initial', baud=port.baudrate, settings=initial, firmware_version=version, host=socket.gethostname())
    if initial != BASELINE or version != 0x4706:
        raise RuntimeError('Connected unit settings or firmware differ from the Experiment 1 baseline')

    def record(case, hz, mask, duration):
        path = output / f'{case.lower()}_usb_reads.csv'
        expected = (mask, RATE_CODES[hz], BAUD_CODES[port.baudrate])
        if settings(port) != expected:
            raise RuntimeError(f'{case} configuration did not match {expected}')
        report('start', case=case, baud=port.baudrate, rate_hz=hz, mask=mask, target_s=duration, file=path.name)

        def progress(event, **details):
            report(event, case=case, **details)

        stats = capture(port, path, duration, progress)
        after = settings(port)
        verdict = screen_capture(path, mask, hz)
        if after != expected:
            verdict['reliable'] = False
        report('complete', case=case, **stats, **verdict, final_settings=after)
        return verdict['reliable']

    best_baud = 9600
    try:
        for case, baud in zip(('2B', '2C', '2D', '2E'), tuple(BAUD_CODES)[1:], strict=True):
            passed, current = change_baud(port, baud)
            report('baud_probe', case=case, baud=baud, confirmed=passed, active_baud=port.baudrate, settings=current)
            if passed and record(case, hz=10, mask=BASELINE[0], duration=300):
                best_baud = baud

        report('selected_baud', baud=best_baud)
        available, _ = change_baud(port, best_baud)
        if not available:
            raise RuntimeError(f'Could not reselect {best_baud:,} baud for the output-rate sweep')
        set_register(port, 0x02, FAST_MASK)
        for case, hz in zip(('3A', '3B', '3C', '3D'), RATE_CODES, strict=True):
            if hz * len(packet_types(FAST_MASK)) * FRAME_SIZE * 10 > best_baud:
                report('rate_skipped', case=case, rate_hz=hz, baud=best_baud, reason='exceeds 8N1 wire capacity')
                continue
            set_register(port, 0x03, RATE_CODES[hz])
            current = settings(port)
            if current != (FAST_MASK, RATE_CODES[hz], BAUD_CODES[best_baud]):
                report('rate_skipped', case=case, rate_hz=hz, baud=best_baud, reason='register readback differed', settings=current)
                continue
            record(case, hz, FAST_MASK, duration=rate_seconds)
    finally:
        current = find_link(port, port.baudrate, 9600)
        if current[1] != initial[1]:
            set_register(port, 0x03, initial[1])
        if current[0] != initial[0]:
            set_register(port, 0x02, initial[0])
        passed, restored = change_baud(port, 9600)
        if not passed or restored != initial:
            raise RuntimeError(f'Baseline restoration failed, active settings {restored}')
        report('restored', baud=port.baudrate, settings=restored)


def stop_run(signum, _):
    raise KeyboardInterrupt(f'Received signal {signum}')


def main():
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--output', type=Path, default=Path('imu/experiments_2_3'))
    parser.add_argument('--rate-seconds', type=int, default=120)
    args = parser.parse_args()
    if args.rate_seconds <= 0:
        parser.error('--rate-seconds must be positive')
    signal.signal(signal.SIGTERM, stop_run)
    args.output.mkdir()
    with (args.output / 'session.jsonl').open('x', buffering=1) as log:
        def report(event, **details):
            record = json.dumps(dict(time=datetime.now().astimezone().isoformat(), event=event, **details))
            print(record, file=log)
            print(record, flush=True)

        with serial.Serial(args.port, baudrate=9600, timeout=0, write_timeout=1, exclusive=True) as port:
            run(port, args.output, args.rate_seconds, report)


if __name__ == '__main__':
    main()

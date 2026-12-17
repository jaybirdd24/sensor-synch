#!/usr/bin/env python3
"""Analyze USB serial arrival timing and LinuxPTP clock offsets from WIT IMU captures."""

import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
from itertools import pairwise
import json
from math import sqrt
from pathlib import Path
import re
from statistics import fmean, linear_regression, stdev

from run_characterisation import BASELINE, CAPTURE_DIRECTORY, FRAME_SIZE, PTP_SERVICES, clock_ms, frames, packet_types

DAY_MS = 86_400_000
JOURNAL_PREFIX = re.compile(r'^.*?\b(?:ptp4l|phc2sys)\[[\d.]+\]:\s*(?:\[[^]]+\]\s*)?')
PTP_OFFSET = {
    'ptp4l': re.compile(r'^master offset\s+([+-]?\d+)\s+(s\d+)\b'),
    'phc2sys': re.compile(r'^CLOCK_REALTIME phc offset\s+([+-]?\d+)\s+(s\d+)\b'),
}
PTP_SUMMARY = {
    'ptp4l': re.compile(r'^rms\s+(\d+)\s+max\s+(\d+)\b'),
    'phc2sys': re.compile(r'^CLOCK_REALTIME rms\s+(\d+)\s+max\s+(\d+)\b'),
}


@dataclass(frozen=True)
class Run:
    case: str
    baud: int
    rate_hz: int
    mask: int
    path: Path
    capture_window_ns: tuple[int, int] | None = None


@dataclass(frozen=True, slots=True)
class Frame:
    offset: int
    data: bytes
    read_index: int
    raw_ns: int
    host_ns: int
    realtime_ns: int | None = None

    @property
    def kind(self):
        return self.data[1]


def load_reads(path):
    stream = bytearray()
    ends, times = [], []
    with path.open(newline='') as file:
        reader = csv.DictReader(file)
        has_realtime = 'host_realtime_ns' in (reader.fieldnames or ())
        for row in reader:
            stream.extend(bytes.fromhex(row['bytes_hex']))
            ends.append(len(stream))
            times.append((int(row['host_monotonic_raw_ns']), int(row['host_monotonic_ns']),
                          int(row['host_realtime_ns']) if has_realtime else None))
    if any(a[0] >= b[0] or a[1] >= b[1] for a, b in pairwise(times)):
        raise ValueError(f'Unordered host read timestamps in {path}')
    decoded = []
    for offset, frame in frames(stream):
        read_index = bisect_left(ends, offset + FRAME_SIZE)
        decoded.append(Frame(offset, bytes(frame), read_index, *times[read_index]))
    return stream, ends, times, decoded


def percentile(sorted_values, fraction):
    position = (len(sorted_values) - 1) * fraction
    left = int(position)
    right = min(left + 1, len(sorted_values) - 1)
    return sorted_values[left] + (position - left) * (sorted_values[right] - sorted_values[left])


def distribution(values):
    ordered = sorted(values)
    if not ordered:
        return dict(n=0, min=None, median=None, p95=None, p99=None, max=None, mean=None, sd=None)
    return dict(n=len(ordered), min=ordered[0], median=percentile(ordered, 0.5),
                p95=percentile(ordered, 0.95), p99=percentile(ordered, 0.99),
                max=ordered[-1], mean=fmean(ordered), sd=stdev(ordered) if len(ordered) > 1 else None)


def ptp_statistics(path, service, window_ns):
    start_ns, end_ns = window_ns
    offsets, servo_states, summaries = [], Counter(), []
    with path.open() as journal:
        for line in journal:
            entry = json.loads(line)
            stamp_ns = int(entry['__MONOTONIC_TIMESTAMP']) * 1000
            message = entry.get('MESSAGE')
            if not start_ns <= stamp_ns < end_ns or not isinstance(message, str):
                continue
            message = JOURNAL_PREFIX.sub('', message)
            if match := PTP_OFFSET[service].match(message):
                offsets.append(int(match[1]))
                servo_states[match[2]] += 1
            elif match := PTP_SUMMARY[service].match(message):
                summaries.append((int(match[1]), int(match[2])))
    absolute = sorted(map(abs, offsets))
    return dict(samples=len(offsets), servo_states=dict(servo_states),
                mean_offset_ns=fmean(offsets) if offsets else None,
                rms_offset_ns=sqrt(fmean(offset * offset for offset in offsets)) if offsets else None,
                p95_absolute_offset_ns=percentile(absolute, 0.95) if absolute else None,
                p99_absolute_offset_ns=percentile(absolute, 0.99) if absolute else None,
                max_absolute_offset_ns=absolute[-1] if absolute else None,
                summary_windows=len(summaries),
                summary_window_rms_ns=distribution(rms for rms, _ in summaries),
                summary_max_absolute_offset_ns=max((peak for _, peak in summaries), default=None))


def cycle_groups(decoded, expected):
    groups, current = [], []
    for frame in decoded:
        if frame.kind == 0x50:
            if current:
                groups.append(current)
            current = [frame]
        elif current:
            current.append(frame)
    if current:
        groups.append(current)
    complete, incomplete = [], 0
    for group in groups:
        consecutive = all(b.offset - a.offset == FRAME_SIZE for a, b in pairwise(group))
        if tuple(f.kind for f in group) == expected and consecutive:
            complete.append(group)
        elif group is not groups[-1] or tuple(f.kind for f in group) != expected[:len(group)]:
            incomplete += 1
    return complete, incomplete


def delay_ms(left, right):
    return (right.raw_ns - left.raw_ns) / 1e6


def fit_ppm(host, chip):
    if len(host) < 2 or host[-1] <= host[0]:
        return None
    return (linear_regression(host, chip).slope - 1) * 1e6


def clock_statistics(time_frames, target_ms, realtime_backward_reads=0):
    valid = [frame for frame in time_frames if frame.data[5] < 24 and frame.data[6] < 60
             and frame.data[7] < 60 and int.from_bytes(frame.data[8:10], 'little') < 1000]
    if len(valid) < 2:
        return {'invalid_time_fields': len(time_frames) - len(valid)}
    raw_ms = [(f.raw_ns - valid[0].raw_ns) / 1e6 for f in valid]
    host_ms = [(f.host_ns - valid[0].host_ns) / 1e6 for f in valid]
    device = [clock_ms(f.data) for f in valid]
    steps = [end - start for start, end in pairwise(device)]
    steps = [step + DAY_MS if step < -DAY_MS / 2 else step for step in steps]
    chip_ms = [0]
    for step in steps:
        chip_ms.append(chip_ms[-1] + step)
    backwards = sum(step < 0 for step in steps)
    block_fits = []
    if not backwards:
        for lo_ms in range(0, int(raw_ms[-1]), 30_000):
            lo = bisect_left(raw_ms, lo_ms)
            hi = bisect_left(raw_ms, lo_ms + 30_000)
            if hi - lo > 1 and raw_ms[hi - 1] - raw_ms[lo] > 29_000:
                block_fits.append(fit_ppm(raw_ms[lo:hi], chip_ms[lo:hi]))
    stats = dict(invalid_time_fields=len(time_frames) - len(valid), steps_ms=dict(sorted(Counter(steps).items())),
                 expected_step_ms=target_ms, repeated_steps=steps.count(0), backward_steps=backwards,
                 irregular_steps=sum(step != target_ms for step in steps),
                 extra_periods=sum(step // target_ms - 1 for step in steps if step > target_ms and step % target_ms == 0),
                 seconds=raw_ms[-1] / 1000, elapsed_device_ms=chip_ms[-1], lead_ms=chip_ms[-1] - raw_ms[-1],
                 raw_ppm=None if backwards else fit_ppm(raw_ms, chip_ms),
                 monotonic_ppm=None if backwards else fit_ppm(host_ms, chip_ms),
                 block_raw_ppm=block_fits,
                 dates=dict(Counter(f.data[2:5].hex() for f in valid)))
    if valid[0].realtime_ns is not None:
        stats['realtime_ppm'] = None
        if not (backwards or realtime_backward_reads):
            realtime_ms = [(f.realtime_ns - valid[0].realtime_ns) / 1e6 for f in valid]
            stats['realtime_ppm'] = fit_ppm(realtime_ms, chip_ms)
    return stats


def packet_timing(decoded, cycles, period_ms):
    same_type, adjacent = defaultdict(list), defaultdict(list)
    for frame in decoded:
        same_type[frame.kind].append(frame)
    for a, b in pairwise(decoded):
        if b.offset == a.offset + FRAME_SIZE:
            adjacent[(a.kind, b.kind)].append(delay_ms(a, b))
    type_stats = {}
    for kind, sequence in same_type.items():
        intervals = [delay_ms(a, b) for a, b in pairwise(sequence)]
        type_stats[f'{kind:02X}'] = dict(count=len(sequence), arrival_ms=distribution(intervals),
                                        jitter_ms=distribution(abs(interval - period_ms) for interval in intervals))
    pair_stats = {}
    for (left, right), delays in sorted(adjacent.items()):
        pair_stats[f'{left:02X}→{right:02X}'] = dict(delay_ms=distribution(delays), shared_read=delays.count(0))
    return type_stats, pair_stats, distribution(delay_ms(g[0], g[-1]) for g in cycles)


def interior_damage(stream, decoded):
    skipped = corrupt_candidates = 0
    for left, right in pairwise(decoded):
        start = left.offset + FRAME_SIZE
        skipped += right.offset - start
        for offset in range(start, right.offset):
            frame = stream[offset:offset + FRAME_SIZE]
            if frame[0] == 0x55 and 0x50 <= frame[1] <= 0x5A and sum(frame[:10]) % 256 != frame[10]:
                corrupt_candidates += 1
    return skipped, corrupt_candidates


def analyze(run):
    stream, ends, times, decoded = load_reads(run.path)
    if len(decoded) < 2:
        raise ValueError(f'{run.case} contains fewer than two valid frames')
    expected = packet_types(run.mask)
    target_ms = 1000 // run.rate_hz
    cycles, incomplete = cycle_groups(decoded, expected)
    timer = [frame for frame in decoded if frame.kind == 0x50]
    per_type, adjacent, cycle_span = packet_timing(decoded, cycles, target_ms)
    read_sizes = Counter(b - a for a, b in pairwise([0, *ends]))
    read_completed = Counter(frame.read_index for frame in decoded)
    batching = Counter(read_completed.values())
    batching[0] = len(ends) - len(read_completed)
    multi_read = sum(count for count in read_completed.values() if count > 1)
    cycle_reads = Counter(len({frame.read_index for frame in cycle}) for cycle in cycles)
    skipped, failures = interior_damage(stream, decoded)
    timer_span_ms = delay_ms(timer[0], timer[-1]) if len(timer) > 1 else 0
    rate = (len(timer) - 1) / (timer_span_ms / 1000) if timer_span_ms else None
    realtime_backward_reads = 0
    realtime = None
    if times[0][2] is not None:
        max_change_ns = 0
        for (_, monotonic_a, realtime_a), (_, monotonic_b, realtime_b) in pairwise(times):
            realtime_backward_reads += realtime_b < realtime_a
            max_change_ns = max(max_change_ns, abs((realtime_b - realtime_a) - (monotonic_b - monotonic_a)))
        realtime = dict(first_read_ns=times[0][2], last_read_ns=times[-1][2],
                        backward_reads=realtime_backward_reads, max_realtime_monotonic_delta_change_ns=max_change_ns)
    ptp = {}
    if run.capture_window_ns is not None:
        for service in PTP_SERVICES:
            path = run.path.parent / f'{service}.jsonl'
            ptp[service] = ptp_statistics(path, service, run.capture_window_ns) if path.is_file() else None
    row = dict(
        case=run.case, baud=run.baud, configured_hz=run.rate_hz, mask=f'0x{run.mask:04X}', file=run.path.name,
        capture_s=(times[-1][0] - times[0][0]) / 1e9, time_frame_hz=rate, bytes=len(stream),
        valid_frames=len(decoded), complete_cycles=len(cycles), interior_incomplete_cycles=incomplete,
        unexpected_types=sum(frame.kind not in expected for frame in decoded),
        leading_bytes=decoded[0].offset, trailing_bytes=len(stream) - decoded[-1].offset - FRAME_SIZE,
        interior_skipped_bytes=skipped, bad_checksum_candidates=failures,
        per_type=per_type, packet_pairs=adjacent, cycle_span_ms=cycle_span,
        uart_serialization_ms=len(expected) * FRAME_SIZE * 10_000 / run.baud,
        uart_first_to_last_ms=(len(expected) - 1) * FRAME_SIZE * 10_000 / run.baud,
        reads=len(ends), read_sizes=dict(sorted(read_sizes.items())),
        frames_per_read=dict(sorted(batching.items())), frames_in_shared_reads_pct=100 * multi_read / len(decoded),
        reads_per_complete_cycle=dict(sorted(cycle_reads.items())),
        clock=clock_statistics(timer, target_ms, realtime_backward_reads))
    if realtime is not None:
        row['host_realtime'] = realtime
    if ptp:
        row['ptp'] = ptp
    return row


def write_csvs(directory, rows):
    with (directory / 'summary.csv').open('w', newline='') as handle:
        csv_out = csv.writer(handle)
        csv_out.writerow(('case', 'baud', 'configured_hz', 'mask', 'capture_s', 'observed_hz',
                          'valid_frames', 'complete_cycles', 'interior_skipped_bytes', 'bad_checksum_candidates',
                          'interior_incomplete_cycles', 'unexpected_frames', 'clock_steps_ms',
                          'median_interval_ms', 'p95_abs_jitter_ms', 'p99_abs_jitter_ms',
                          'max_abs_jitter_ms', 'uart_first_to_last_ms', 'median_cycle_span_ms',
                          'p99_cycle_span_ms', 'serial_reads', 'frames_in_shared_reads_pct',
                          'raw_clock_ppm', 'monotonic_clock_ppm', 'end_lead_ms', 'realtime_clock_ppm'))
        for row in rows:
            timer = row['per_type'].get('50', {})
            jitter = timer.get('jitter_ms', {})
            clock = row['clock']
            csv_out.writerow((row['case'], row['baud'], row['configured_hz'], row['mask'],
                              row['capture_s'], row['time_frame_hz'], row['valid_frames'], row['complete_cycles'],
                              row['interior_skipped_bytes'], row['bad_checksum_candidates'],
                              row['interior_incomplete_cycles'], row['unexpected_types'],
                              json.dumps(clock.get('steps_ms')), timer.get('arrival_ms', {}).get('median'),
                              jitter.get('p95'), jitter.get('p99'), jitter.get('max'), row['uart_first_to_last_ms'],
                              row['cycle_span_ms']['median'], row['cycle_span_ms']['p99'], row['reads'],
                              row['frames_in_shared_reads_pct'], clock.get('raw_ppm'),
                              clock.get('monotonic_ppm'), clock.get('lead_ms'), clock.get('realtime_ppm')))

    with (directory / 'packet_intervals.csv').open('w', newline='') as handle:
        csv_out = csv.writer(handle)
        csv_out.writerow(('case', 'comparison', 'first_id', 'second_id', 'intervals', 'minimum_ms',
                          'median_ms', 'p95_ms', 'p99_ms', 'maximum_ms', 'standard_deviation_ms',
                          'same_read_count', 'p99_nominal_abs_error_ms'))
        for row in rows:
            for kind, entry in row['per_type'].items():
                interval = entry['arrival_ms']
                csv_out.writerow((row['case'], 'same_type', kind, kind, interval['n'], interval['min'],
                                  interval['median'], interval['p95'], interval['p99'], interval['max'], interval['sd'],
                                  None, entry['jitter_ms']['p99']))
            for pair, entry in row['packet_pairs'].items():
                first, second = pair.split('→')
                delay = entry['delay_ms']
                csv_out.writerow((row['case'], 'adjacent', first, second, delay['n'], delay['min'],
                                  delay['median'], delay['p95'], delay['p99'], delay['max'], delay['sd'],
                                  entry['shared_read'], None))

    with (directory / 'usb_read_batching.csv').open('w', newline='') as handle:
        csv_out = csv.writer(handle)
        csv_out.writerow(('case', 'distribution', 'value', 'count'))
        for row in rows:
            for kind in ('read_sizes', 'frames_per_read', 'reads_per_complete_cycle'):
                for value, count in row[kind].items():
                    csv_out.writerow((row['case'], kind, value, count))


def load_runs(directory, baseline):
    events = [json.loads(line) for line in (directory / 'session.jsonl').read_text().splitlines()]
    completed = {event['case']: event for event in events if event['event'] == 'complete'}
    runs = []
    if any(event['event'] == 'baud_probe' for event in events):
        runs.append(Run('2A', 9600, 10, BASELINE[0], baseline))
    for event in events:
        if event['event'] == 'start' and event['case'] in completed:
            result = completed[event['case']]
            window = None
            if 'start_monotonic_ns' in result:
                window = (result['start_monotonic_ns'], result['end_monotonic_ns'])
            runs.append(Run(event['case'], event['baud'], event['rate_hz'], event['mask'], directory / event['file'], window))
    return runs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, default=CAPTURE_DIRECTORY)
    parser.add_argument('--baseline', type=Path, default=Path('imu/experiment_1_usb_reads.csv'))
    parser.add_argument('--output', type=Path, help='directory for analysis tables, defaults to the capture directory')
    args = parser.parse_args()
    output = args.output or args.directory
    output.mkdir(parents=True, exist_ok=True)
    runs = load_runs(args.directory, args.baseline)
    if not runs:
        parser.error(f'No completed captures in {args.directory}')
    rows = [analyze(run) for run in runs]
    write_csvs(output, rows)
    (output / 'metrics.json').write_text(json.dumps(rows, indent=2) + '\n')
    print(f'Analyzed {len(rows)} completed captures in {output}')


if __name__ == '__main__':
    main()

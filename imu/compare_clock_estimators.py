#!/usr/bin/env python3
"""Replay the 200 Hz IMU clock against recorded UTC USB arrivals."""

import argparse
import csv
from dataclasses import dataclass
from math import expm1
from pathlib import Path

import numpy as np

from analyze_characterisation import DAY_MS, load_reads
from run_characterisation import CAPTURE_DIRECTORY, CAPTURE_HZ, clock_ms

HZ = CAPTURE_HZ
TRAIN_END = 60 * HZ
TEST_START = 300 * HZ
WINDOWS_S = (1, 2, 5, 10, 30, 60)
PLL_CONSTANTS_S = (.5, 1, 2, 5, 10, 30)
KALMAN_WALKS_PPM = (.1, .3, 1, 3, 10, 30)


@dataclass(frozen=True)
class Replay:
    tick: np.ndarray
    read: np.ndarray
    offset: np.ndarray
    observations: np.ndarray
    past_count: np.ndarray

    @classmethod
    def from_arrivals(cls, read, arrival_seconds):
        tick = np.arange(len(read), dtype=np.int64)
        offset = arrival_seconds - tick / HZ
        # One timestamp per USB read. Use its latest completed time frame.
        observations = tick[np.r_[read[1:] != read[:-1], True]]
        past_count = np.searchsorted(read[observations], read, side='left')
        return cls(tick, read, offset, observations, past_count)

    def past_observations(self, stop):
        return self.observations[:self.past_count[stop]]


def load_capture(directory):
    _, _, _, frames = load_reads(directory / 'usb_reads.csv')
    time_frames = [frame for frame in frames if frame.kind == 0x50]
    if len(time_frames) < TEST_START + HZ or any(f.realtime_ns is None for f in time_frames):
        raise ValueError('Expected at least 301 seconds of time packets and realtime timestamps')
    device_ms = np.array([clock_ms(frame.data) for frame in time_frames])
    if np.any(np.diff(device_ms) % DAY_MS != 1000 // HZ):
        raise ValueError('Replay requires one continuous sequence of 5 ms device timestamps')
    arrival_ns = np.array([frame.realtime_ns for frame in time_frames], dtype=np.int64)
    if np.any(np.diff(arrival_ns) < 0):
        raise ValueError('Realtime arrivals must be nondecreasing')
    read = np.array([frame.read_index for frame in time_frames], dtype=np.int64)
    if read[TRAIN_END] == read[TRAIN_END - 1] or read[TEST_START] == read[TEST_START - 1]:
        raise ValueError('A split boundary falls inside a USB read')
    return Replay.from_arrivals(read, (arrival_ns - arrival_ns[0]) * 1e-9)


def fixed_period_fit(replay, stop):
    past = replay.past_observations(stop)
    return np.polynomial.polynomial.polyfit(past, replay.offset[past], 1)


def rolling_offset(replay, window_s, fixed_fit, start):
    intercept, slope = fixed_fit
    observed = replay.observations
    # Update after the first observed tick of each new device second.
    update_positions = np.flatnonzero(np.r_[True, np.diff(observed // HZ) != 0])
    update_positions = update_positions[observed[update_positions] >= start]
    residual = replay.offset[observed] - slope * observed
    lower = np.searchsorted(observed, observed[update_positions] - window_s * HZ, side='right')
    offsets = [np.median(residual[lo:hi + 1]) for lo, hi in zip(lower, update_positions)]
    previous_update = np.searchsorted(replay.read[observed[update_positions]], replay.read[start:], side='left')
    return slope * replay.tick[start:] + np.asarray([intercept, *offsets])[previous_update]


def rolling_regression(replay, window_s, start):
    tick = replay.tick[start:]
    observed = replay.observations
    end = replay.past_count[start:]
    begin = np.searchsorted(observed, tick - window_s * HZ, side='left')
    count = end - begin
    if np.any(count < 2):
        raise ValueError('Rolling regression requires two prior observations per window')

    def window_sum(values):
        total = np.r_[0, np.cumsum(values)]
        return total[end] - total[begin]

    offset = replay.offset[observed]
    mean_tick = window_sum(observed) / count
    mean_offset = window_sum(offset) / count
    covariance = window_sum(observed * offset) - count * mean_tick * mean_offset
    variance = window_sum(observed**2) - count * mean_tick**2
    return mean_offset + (covariance / variance) * (tick - mean_tick)


def recursive_predictions(replay, fixed_fit, start, update):
    observed = replay.observations
    first = replay.past_count[start] - 1
    phase = fixed_fit[0] + fixed_fit[1] * observed[first]
    rate = fixed_fit[1] * HZ
    phases, rates = np.empty(len(observed) - first), np.empty(len(observed) - first)
    phases[0], rates[0] = phase, rate
    intervals = np.diff(observed[first:]) / HZ
    for position, (dt, measurement) in enumerate(zip(intervals, replay.offset[observed[first + 1:]]), 1):
        predicted_phase = phase + rate * dt
        phase, rate = update(dt, predicted_phase, rate, measurement - predicted_phase)
        phases[position], rates[position] = phase, rate

    # A batch can contain several targets. Its posterior is available only to later reads.
    previous = replay.past_count[start:] - 1
    dt = (replay.tick[start:] - observed[previous]) / HZ
    return phases[previous - first] + rates[previous - first] * dt


def pll_update(time_constant_s):
    def update(dt, phase, rate, innovation):
        # Place both discrete-time error poles at exp(-dt / time_constant_s).
        alpha = -expm1(-2 * dt / time_constant_s)
        beta = expm1(-dt / time_constant_s)**2
        return phase + alpha * innovation, rate + beta * innovation / dt

    return update


def calibration_noise(replay):
    prior = replay.past_observations(TRAIN_END)
    residual = replay.offset[prior].copy()
    ends = np.flatnonzero(np.diff(prior // HZ)) + 1
    for second in np.split(residual, ends):
        second -= np.median(second)
    return max(1e-9, 1.4826 * np.median(np.abs(residual)))


def kalman_update(noise_seconds, rate_walk_ppm):
    measurement_variance = noise_seconds**2
    rate_walk_variance = (rate_walk_ppm * 1e-6)**2
    phase_variance, cross, rate_variance = measurement_variance, 0.0, (100e-6)**2

    def update(dt, phase, rate, innovation):
        nonlocal phase_variance, cross, rate_variance
        # Propagate [phase, frequency] with white noise driving the frequency walk.
        phase_prior = phase_variance + 2 * dt * cross + dt**2 * rate_variance + rate_walk_variance * dt**3 / 3
        cross_prior = cross + dt * rate_variance + rate_walk_variance * dt**2 / 2
        rate_prior = rate_variance + rate_walk_variance * dt
        innovation_variance = phase_prior + measurement_variance
        phase_gain = phase_prior / innovation_variance
        rate_gain = cross_prior / innovation_variance
        phase_variance = (1 - phase_gain) * phase_prior
        cross = (1 - phase_gain) * cross_prior
        rate_variance = rate_prior - rate_gain * cross_prior
        return phase + phase_gain * innovation, rate + rate_gain * innovation

    return update


def offline_fit(replay, start):
    # Recover the original whole-capture fit's direction, device time on host time.
    host = replay.tick / HZ + replay.offset
    intercept, slope = np.polynomial.polynomial.polyfit(host, replay.tick / HZ, 1)
    device = replay.tick[start:] / HZ
    return (device - intercept) / slope - device


def replay_estimators(replay, *, offline_reference=True):
    fixed_fit = fixed_period_fit(replay, TRAIN_END)
    time = replay.tick[TRAIN_END:]
    latest = replay.observations[replay.past_count[TRAIN_END:] - 1]
    predictions = {
        ('A', 'Previous raw arrival'): replay.offset[latest],
        ('B', 'First 60 s fit (causal)'): fixed_fit[0] + fixed_fit[1] * time,
    }
    if offline_reference:
        predictions['B', 'Whole-capture fit (offline)'] = offline_fit(replay, TRAIN_END)
    for window in WINDOWS_S:
        predictions['C', f'{window} s'] = rolling_offset(replay, window, fixed_fit, TRAIN_END)
        predictions['D', f'{window} s'] = rolling_regression(replay, window, TRAIN_END)
    for time_constant in PLL_CONSTANTS_S:
        update = pll_update(time_constant)
        predictions['E', f'{time_constant:g} s'] = recursive_predictions(replay, fixed_fit, TRAIN_END, update)
    noise = calibration_noise(replay)
    for walk in KALMAN_WALKS_PPM:
        update = kalman_update(noise, walk)
        predictions['F', f'{walk:g} ppm/sqrt(s)'] = recursive_predictions(replay, fixed_fit, TRAIN_END, update)
    return predictions


def second_medians(tick, errors_ms):
    edges = np.r_[0, np.flatnonzero(np.diff(tick // HZ)) + 1, len(tick)]
    return tick[edges[:-1]] / HZ, np.array([np.median(errors_ms[a:b]) for a, b in zip(edges[:-1], edges[1:])])


def score(tick, measured, forecast):
    error_ms = (measured - forecast) * 1000
    absolute = np.abs(error_ms)
    _, one_second = second_medians(tick, error_ms)
    # Forecasts contain only the offset. Add the known 5 ms tick when testing monotonicity.
    intervals = 1000 / HZ + np.diff(forecast) * 1000
    return {
        'samples': len(tick), 'median_signed_ms': np.median(error_ms),
        'median_abs_ms': np.median(absolute), 'p95_abs_ms': np.quantile(absolute, .95),
        'p99_abs_ms': np.quantile(absolute, .99), 'rms_ms': np.sqrt(np.mean(error_ms**2)),
        'max_abs_ms': absolute.max(), 'p95_abs_1s_median_ms': np.quantile(np.abs(one_second), .95),
        'p99_period_error_ms': np.quantile(np.abs(intervals - 1000 / HZ), .99),
        'max_period_error_ms': np.max(np.abs(intervals - 1000 / HZ)),
        'nonincreasing_forecasts': np.count_nonzero(intervals <= 0.0000005),
    }


def evaluate(replay, predictions, window, segment):
    rows = []
    for (method, setting), forecast in predictions.items():
        estimate = forecast[window.start - TRAIN_END:window.stop - TRAIN_END]
        rows.append({'method': method, 'setting': setting, 'segment': segment,
                     **score(replay.tick[window], replay.offset[window], estimate)})

    raw = score(replay.tick[window], replay.offset[window], replay.offset[window])
    for key in ('median_signed_ms', 'median_abs_ms', 'p95_abs_ms', 'p99_abs_ms',
                'rms_ms', 'max_abs_ms', 'p95_abs_1s_median_ms'):
        raw[key] = None
    rows.insert(0, {'method': 'A', 'setting': 'Raw arrival (timestamp only)', 'segment': segment, **raw})
    return rows


def select_settings(validation):
    return {method: min((row for row in validation if row['method'] == method),
                        key=lambda row: (row['p95_abs_ms'], row['p99_abs_ms']))['setting']
            for method in ('C', 'D', 'E', 'F')}


def plot_results(path, replay, predictions, validation, test, selected):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter, LogLocator

    colors = {'A': '#596777', 'C': '#a74c28', 'D': '#245a92', 'E': '#087d77', 'F': '#7546a0'}
    names = {'A': 'Previous raw arrival', 'C': 'Rolling offset', 'D': 'Rolling regression',
             'E': 'Software PLL', 'F': 'Kalman'}
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': '#172c42',
                         'axes.labelcolor': '#172c42', 'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.edgecolor': '#a6b6c7', 'figure.facecolor': 'white'})
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained')
    fig.suptitle('Causal IMU clock replay at 200 Hz', x=.055, ha='left', fontsize=18, fontweight='bold')

    def label(ax, title, x, y):
        ax.set_title(title, loc='left', fontsize=12, fontweight='bold', pad=8)
        ax.set(xlabel=x, ylabel=y)
        ax.grid(True, color='#e2e9ef', linewidth=.7)
        ax.set_axisbelow(True)

    ax = axes[0, 0]
    label(ax, 'Sensitivity to rolling window length', 'Window (s)', 'P95 absolute forecast error (ms)')
    for method in ('C', 'D'):
        for rows, style in ((validation, '--'), (test, '-')):
            values = [row['p95_abs_ms'] for row in rows if row['method'] == method]
            ax.plot(WINDOWS_S, values, style, color=colors[method], marker='o', ms=3.5,
                    label=f"{method} {rows[0]['segment']}")
    ax.set(xscale='log', yscale='log', xticks=WINDOWS_S, xticklabels=WINDOWS_S)
    ax.yaxis.set_major_locator(LogLocator(subs=(1, 2, 5)))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f'{value:g}'))
    ax.legend(frameon=False, ncol=2, loc='upper left', fontsize=9)

    shown = [('A', 'Previous raw arrival'), *selected.items()]
    test_rows = {(row['method'], row['setting']): row for row in test}
    ax = axes[0, 1]
    label(ax, 'Held-out arrival prediction error', 'Absolute forecast error (ms)', '')
    for y, key in enumerate(shown):
        row = test_rows[key]
        ax.hlines(y, row['p95_abs_ms'], row['p99_abs_ms'], color=colors[key[0]], linewidth=2)
        ax.scatter(row['p95_abs_ms'], y, color=colors[key[0]], s=30)
        ax.scatter(row['p99_abs_ms'], y, edgecolors=colors[key[0]], facecolors='white', s=30)
    ax.scatter([], [], color='#172c42', s=30, label='P95')
    ax.scatter([], [], edgecolors='#172c42', facecolors='white', s=30, label='P99')
    limit = max(test_rows[key]['p99_abs_ms'] for key in shown) * 1.2
    ax.set(yticks=range(len(shown)), yticklabels=[names[method] for method, _ in shown],
           ylim=(len(shown) - .5, -.5), xlim=(0, max(limit, .001)))
    ax.legend(frameon=False, loc='lower right', fontsize=9)

    ax = axes[1, 0]
    label(ax, 'Timing residual over the held-out segment', 'Device time since first packet (min)', '1 s median error (ms)')
    for key in shown[1:]:
        forecast = predictions[key][TEST_START - TRAIN_END:]
        err_ms = (replay.offset[TEST_START:] - forecast) * 1000
        seconds, medians = second_medians(replay.tick[TEST_START:], err_ms)
        ax.plot(seconds / 60, medians, color=colors[key[0]], lw=1, alpha=.85, label=key[0])
    ax.axhline(0, color='#8594a3', lw=.75)
    ax.set(xlim=(5, len(replay.tick) / HZ / 60))
    ax.legend(frameon=False, ncol=4, loc='upper left', fontsize=9)

    ax = axes[1, 1]
    label(ax, 'Largest departure from a 5 ms output interval', 'Maximum interval error (µs)', '')
    shown[0] = ('A', 'Raw arrival (timestamp only)')
    maxima = [test_rows[key]['max_period_error_ms'] * 1000 for key in shown]
    floor = .001  # One nanosecond, the capture timestamp resolution.
    start = max(floor, min(maxima) / 2)
    for y, (key, error_us) in enumerate(zip(shown, maxima)):
        error_us = max(error_us, floor)
        ax.hlines(y, start, error_us, color=colors[key[0]], lw=2)
        ax.scatter(error_us, y, color=colors[key[0]], s=30)
    ax.set(xscale='log', xlim=(start, max(max(maxima) * 1.4, floor * 10)), yticks=range(len(shown)),
           yticklabels=['Raw arrival', *[names[method] for method, _ in shown[1:]]], ylim=(len(shown) - .5, -.5))
    ax.xaxis.set_major_formatter(FuncFormatter(lambda value, _: f'{value:,.0f}' if value >= 1 else f'{value:g}'))
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, default=CAPTURE_DIRECTORY, help='existing 200 Hz capture')
    parser.add_argument('--output', type=Path, help='defaults to clock_estimation within the capture directory')
    args = parser.parse_args()
    replay = load_capture(args.directory)
    predictions = replay_estimators(replay)
    validation = evaluate(replay, predictions, slice(TRAIN_END, TEST_START), 'validation')
    selected = select_settings(validation)
    test = evaluate(replay, predictions, slice(TEST_START, len(replay.tick)), 'test')
    rows = validation + test
    for row in rows:
        row['selected_in_validation'] = selected.get(row['method']) == row['setting']
    output = args.output or args.directory / 'clock_estimation'
    output.mkdir(parents=True, exist_ok=True)
    with (output / 'scores.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    plot_results(output / 'comparison.png', replay, predictions, validation, test, selected)
    print(f'Scored {len(replay.tick) - TEST_START:,} test predictions per method in {output}')


if __name__ == '__main__':
    main()

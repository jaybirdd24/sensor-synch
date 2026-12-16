#!/usr/bin/env python3
"""Report per-sample timing and synchronisation from LinuxPTP ptp4l logs."""

import argparse
import csv
from collections import Counter
from dataclasses import dataclass
from html import escape
import json
import math
from pathlib import Path
import re
import statistics


EXPERIMENTS = {
    "router-idle": ("Router, idle network", 15, "Baseline performance"),
    "direct": ("Direct Ethernet connection", 15, "Isolate router-induced error"),
    "router-heavy": ("Router, heavy network traffic", 15, "Simulate sensor data transmission"),
    "router-extended": ("Router, extended operation", 60, "Assess stability and outliers"),
    "gnss": ("GNSS signal loss and recovery", 10, "Assess holdover and recovery"),
}
LOG_LINE = re.compile(r"\bptp4l\[(\d+(?:\.\d+)?)\]:\s*(.*)")
OFFSET = re.compile(
    r"master offset\s+([+-]?\d+)\s+s(\d+)\s+freq\s+([+-]?\d+)\s+path delay\s+([+-]?\d+)\b"
)
PORT = re.compile(r"port \d+(?:\s+\([^)]*\))?:\s+(\w+) to (\w+) on \w+")
FOLLOWER = {"SLAVE", "CLIENT", "TIME_RECEIVER"}
METRICS = {
    "mean_offset_ns": "Mean",
    "rms_offset_ns": "RMS",
    "std_dev_ns": "Std dev",
    "p95_absolute_offset_ns": "P95 |offset|",
    "p99_absolute_offset_ns": "P99 |offset|",
    "max_absolute_offset_ns": "Max |offset|",
}


@dataclass(frozen=True)
class Sample:
    elapsed: float
    offset: int
    state: int
    frequency: int
    delay: int


@dataclass
class Loss:
    start: float
    evidence: str
    recovery: float | None = None


@dataclass
class Capture:
    path: Path
    experiment: str | None
    duration: float
    samples: list[Sample]
    first_lock: float | None
    losses: list[Loss]
    cadence: float | None
    gaps: list[tuple[float, float]]
    skipped_offsets: int

    @property
    def label(self):
        return EXPERIMENTS[self.experiment][0] if self.experiment else "Unassigned capture"


def read_capture(path, experiment):
    samples, losses = [], []
    first_stamp = last_stamp = first_lock = None
    active_loss = None
    skipped_offsets = 0

    with path.open(encoding="utf-8", errors="replace") as log:
        for line_number, line in enumerate(log, 1):
            match = LOG_LINE.search(line)
            if not match:
                continue
            stamp, message = float(match[1]), match[2]
            if last_stamp is not None and stamp < last_stamp:
                raise ValueError(f"{path}:{line_number}: ptp4l timestamp went backwards. "
                                 "Use one chronological capture per file.")
            if first_stamp is None:
                first_stamp = stamp
            last_stamp = stamp
            elapsed = round(stamp - first_stamp, 6)

            lock_seen = False
            follower_departure = False
            loss_evidence = None
            if match := OFFSET.match(message):
                sample = Sample(elapsed, *map(int, match.groups()))
                samples.append(sample)
                lock_seen = sample.state in (2, 3)
                if sample.state in (0, 1):
                    reason = "unlocked" if sample.state == 0 else "clock step requested"
                    loss_evidence = f"Servo s{sample.state} ({reason})"
            elif message.startswith("master offset"):
                skipped_offsets += 1
            elif match := PORT.match(message):
                old, new = match.groups()
                lock_seen = old not in FOLLOWER and new in FOLLOWER
                follower_departure = old in FOLLOWER and new not in FOLLOWER
                if follower_departure:
                    loss_evidence = message

            if lock_seen:
                if first_lock is None:
                    first_lock = elapsed
                if active_loss is not None:
                    active_loss.recovery = elapsed
                    active_loss = None
            elif loss_evidence and active_loss is None and (follower_departure or first_lock is not None):
                active_loss = Loss(elapsed, loss_evidence)
                losses.append(active_loss)

    if first_stamp is None:
        raise ValueError(f"{path}: no timestamped ptp4l messages found")
    intervals = [(a.elapsed, b.elapsed) for a, b in zip(samples, samples[1:])
                 if b.elapsed > a.elapsed]
    cadence = None
    gaps = []
    if len(intervals) >= 2:
        cadence = statistics.median(end - start for start, end in intervals)
        gaps = [(start, end) for start, end in intervals if end - start > 3 * cadence + 1e-6]
    return Capture(path, experiment, round(last_stamp - first_stamp, 6), samples,
                   first_lock, losses, cadence, gaps, skipped_offsets)


def offset_metrics(samples):
    if not samples:
        return dict.fromkeys(METRICS)
    signed = [sample.offset for sample in samples]
    absolute = sorted(map(abs, signed))

    def percentile(p):
        index = (len(absolute) - 1) * p
        lo, hi = math.floor(index), math.ceil(index)
        return absolute[lo] + (absolute[hi] - absolute[lo]) * (index - lo)

    return dict(zip(METRICS, (
        statistics.fmean(signed),
        math.sqrt(statistics.fmean(value * value for value in signed)),
        statistics.pstdev(signed),
        percentile(0.95),
        percentile(0.99),
        absolute[-1],
    )))


def report_rows(captures):
    for key, (label, minutes, purpose) in EXPERIMENTS.items():
        runs = [capture for capture in captures if capture.experiment == key]
        for capture in runs or [None]:
            yield label, minutes, purpose, capture
    for capture in captures:
        if capture.experiment is None:
            yield capture.label, None, "", capture


def sync_text(capture):
    if capture.losses:
        open_count = sum(loss.recovery is None for loss in capture.losses)
        count = len(capture.losses)
        text = f"{count} loss" if count == 1 else f"{count} losses"
        return text + (f", {open_count} ongoing at end" if open_count else "")
    return "No loss observed" if capture.first_lock is not None else "No lock observed"


def write_csv_files(directory, rows, captures, settle_seconds):
    with (directory / "summary.csv").open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow([
            "experiment", "source", "target_seconds", "capture_seconds", "scope",
            "start_seconds", "samples", *METRICS, "sync_status", "first_lock_seconds",
            "sync_loss_count", "sample_gap_count", "median_sample_interval_seconds",
            "unparsed_offset_lines",
        ])
        for label, minutes, _, capture in rows:
            target = minutes * 60 if minutes is not None else None
            if capture is None:
                writer.writerow([label, None, target, None, None, None, None,
                                 *([None] * len(METRICS)), "No log supplied", *([None] * 5)])
                continue
            windows = [("full capture", 0, capture.samples)]
            if settle_seconds:
                windows.append(("after startup window", settle_seconds,
                                [sample for sample in capture.samples
                                 if sample.elapsed >= settle_seconds]))
            for scope, start, samples in windows:
                writer.writerow([
                    label, capture.path, target, capture.duration, scope, start, len(samples),
                    *offset_metrics(samples).values(), sync_text(capture), capture.first_lock,
                    len(capture.losses) if capture.losses or capture.first_lock is not None else None,
                    len(capture.gaps) if capture.cadence is not None else None,
                    capture.cadence, capture.skipped_offsets,
                ])

    with (directory / "samples.csv").open("w", encoding="utf-8", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["experiment", "source", "elapsed_seconds", "offset_ns",
                         "absolute_offset_ns", "servo_state", "frequency_ppb", "path_delay_ns"])
        for capture in captures:
            for sample in capture.samples:
                writer.writerow([capture.label, capture.path, sample.elapsed, sample.offset,
                                 abs(sample.offset), f"s{sample.state}", sample.frequency,
                                 sample.delay])


def cells(values, tag="td"):
    return "".join(f"<{tag}>{escape(str(value))}</{tag}>" for value in values)


def metric_cells(samples):
    return cells(f"{value:,.2f}" if value is not None else "—"
                 for value in offset_metrics(samples).values())


def duration_text(seconds):
    minutes, seconds = divmod(round(seconds, 1), 60)
    return f"{int(minutes)}m {seconds:04.1f}s"


def chart(capture, samples, start, label):
    data = json.dumps({
        "points": [(sample.elapsed, sample.offset) for sample in samples],
        "start": start,
        "end": capture.duration,
        "gaps": capture.gaps,
        "losses": [(loss.start, loss.recovery) for loss in capture.losses],
    }, separators=(",", ":"))
    return (f"<figure><figcaption>{escape(label)}</figcaption>"
            f"<canvas aria-label=\"Signed offset in nanoseconds, {escape(label)}\" "
            f"role=\"img\" data-chart='{data}'></canvas></figure>")


def capture_section(capture, settle_seconds):
    facts = [sync_text(capture)]
    if capture.first_lock is not None:
        facts.append(f"First lock at {capture.first_lock:.3f} s")
    states = Counter(sample.state for sample in capture.samples)
    if states:
        facts.append("Servo samples " + ", ".join(f"s{state} × {count:,}"
                                                  for state, count in sorted(states.items())))
    if capture.cadence is not None:
        facts.append(f"{len(capture.gaps)} sample gaps · {capture.cadence:.3f} s median interval")
    else:
        facts.append("Too few distinct sample timestamps to assess gaps")
    if capture.skipped_offsets:
        facts.append(f"{capture.skipped_offsets:,} unparsed offset lines")

    notes = []
    for loss in capture.losses:
        recovery = ("recovery not observed before capture ended" if loss.recovery is None
                    else f"lock observed again at {loss.recovery:.3f} s "
                         f"({loss.recovery - loss.start:.3f} s after loss)")
        notes.append(f"PTP loss at {loss.start:.3f} s · {loss.evidence} · {recovery}")
    for start, end in capture.gaps:
        notes.append(f"Sample gap from {start:.3f} to {end:.3f} s ({end - start:.3f} s)")
    events_html = ("<details><summary>Event timeline</summary><ul>"
                   + "".join(f"<li>{escape(note)}</li>" for note in notes)
                   + "</ul></details>") if notes else ""

    plots = ""
    if capture.samples:
        peak = max(capture.samples, key=lambda sample: abs(sample.offset))
        facts.append(f"Peak signed offset {peak.offset:+,} ns at {peak.elapsed:.3f} s")
        plots = chart(capture, capture.samples, 0, "Full capture")
    else:
        facts.append("No per-sample offsets found. Check whether ptp4l logged aggregate statistics.")

    comparison = ""
    if settle_seconds:
        later = [sample for sample in capture.samples if sample.elapsed >= settle_seconds]
        if later:
            plots += chart(capture, later, settle_seconds, f"After the first {settle_seconds:g} s")
            comparison = (
                "<div class='scroll'><table class='metrics'><caption>Offset statistics after the first "
                f"{settle_seconds:g} s (ns)</caption><thead><tr>"
                + cells(["Samples", *METRICS.values()], "th") + "</tr></thead><tbody><tr>"
                + cells([f"{len(later):,}"]) + metric_cells(later) + "</tr></tbody></table></div>"
            )
        elif capture.samples:
            facts.append(f"No offset samples at or after {settle_seconds:g} s")

    return (
        f"<section><h2>{escape(capture.label)}</h2><p class='source'>"
        f"{escape(str(capture.path))} · {duration_text(capture.duration)}</p>"
        f"<p>{escape(' · '.join(facts))}</p>{comparison}{events_html}"
        f"<div class='charts'>{plots}</div></section>"
    )


def write_html(path, rows, captures, settle_seconds):
    table_rows = []
    for label, minutes, purpose, capture in rows:
        experiment = f"<th scope='row'>{escape(label)}<small>{escape(purpose)}</small></th>"
        planned = cells([f"{minutes}m" if minutes is not None else "—"])
        if capture is None:
            result = "<td colspan='9' class='missing'>No log supplied</td>"
        else:
            filename = f"<small>{escape(str(capture.path))}</small>"
            result = (
                f"<td>{duration_text(capture.duration)}{filename}</td>"
                + cells([f"{len(capture.samples):,}"])
                + metric_cells(capture.samples) + cells([sync_text(capture)])
            )
        table_rows.append(f"<tr>{experiment}{planned}{result}</tr>")

    headings = cells(["Experiment", "Planned", "Recorded", "Samples", *METRICS.values(),
                      "PTP sync"], "th")
    sections = "".join(capture_section(capture, settle_seconds) for capture in captures)
    path.write_text(f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>PTP timing report</title>
<style>{STYLE}</style>
</head>
<body><main>
<header>
  <h1>PTP timing report</h1>
  <p class="downloads"><a href="summary.csv">Summary CSV</a>
  <a href="samples.csv">Samples CSV</a></p>
</header>
<div class="scroll"><table>
<caption>Full-capture comparison · offsets in nanoseconds</caption>
<thead><tr>{headings}</tr></thead>
<tbody>{''.join(table_rows)}</tbody>
</table></div>
{sections}
<footer>
  <h2>Measurement notes</h2>
  <p>Elapsed time starts at the first timestamped ptp4l message. The full-capture
  statistics include every parsed offset, including startup and clock-step samples.
  The post-startup view, when enabled, filters by elapsed time alone. Standard
  deviation is population standard deviation. Absolute percentiles interpolate
  linearly between sorted absolute offsets.</p>
  <p>Initial acquisition ends at the first s2/s3 sample or entry into the follower
  port state. Subsequent s0/s1 samples or departure from the follower state start
  a loss episode. A logged follower-state departure also establishes a loss when
  acquisition happened before the capture. A later s2/s3 sample or entry into the
  follower state closes the episode.
  Losses and initial lock always refer to the full capture. Sample gaps exceed
  three times the median interval between offset samples and are reported separately.
  The charts mark observed loss periods in red and break the line at sample gaps.
  <a href="https://github.com/richardcochran/linuxptp/blob/master/servo.h">LinuxPTP servo states</a></p>
  <p>GNSS holdover and recovery require timestamps from the receiver or grandmaster.
  This report measures the follower's PTP offset to its selected clock.</p>
</footer>
</main><script>{CHART_SCRIPT}</script></body>
</html>
""", encoding="utf-8")


STYLE = """
:root { color-scheme: light; color: #172938; background: #eef3f6;
  font: 15px/1.55 system-ui, sans-serif; }
body { margin: 0; }
main { max-width: 89rem; margin: auto; padding: clamp(1rem, 3vw, 3rem); }
header { display: flex; flex-wrap: wrap; align-items: baseline; justify-content: space-between;
  gap: .5rem 2rem; margin-bottom: 1rem; }
h1, h2, p { margin: 0; }
h1 { font-size: clamp(1.8rem, 4vw, 2.65rem); letter-spacing: -.035em; }
h2 { font-size: 1.2rem; }
a { color: #075e75; }
.downloads { display: flex; gap: 1.2rem; }
.scroll { overflow-x: auto; }
table { width: 100%; border-collapse: collapse; background: white; font-variant-numeric: tabular-nums; }
caption { text-align: left; font-weight: 700; margin-bottom: .5rem; }
thead { background: #183b4e; color: white; }
td, th { padding: .6rem .75rem; text-align: right; white-space: nowrap; border-bottom: 1px solid #dce6ec; }
td:first-child, th:first-child, td:last-child, th:last-child { text-align: left; }
.metrics td:last-child, .metrics th:last-child { text-align: right; }
tbody th { white-space: normal; min-width: 12rem; }
small { display: block; font-weight: 400; color: #4b6372; }
.missing { color: #4b6372; background: #f7f9fb; }
section { margin-top: 1.5rem; padding: clamp(1rem, 2.5vw, 2rem); background: white;
  border: 1px solid #dce6ec; border-radius: .8rem; }
.source { margin: .15rem 0 .75rem; color: #4b6372; overflow-wrap: anywhere; }
section .scroll, details { margin-top: 1rem; }
.charts { display: grid; grid-template-columns: repeat(auto-fit, minmax(min(100%, 27rem), 1fr));
  gap: 1.25rem; }
figure { min-width: 0; margin: 1.15rem 0 0; }
figcaption { font-weight: 650; }
canvas { display: block; width: 100%; height: 260px; }
footer { margin-top: 1.5rem; max-width: 80ch; }
footer p { margin-top: .45rem; color: #4b6372; }
@media print {
  :root { background: white; font-size: 10px; }
  main { max-width: none; padding: 0; }
  thead { color: #172938; background: #eef3f6; }
  td, th { white-space: normal; padding: .3rem; }
  .downloads { display: none; }
  figure { break-inside: avoid; }
}
"""


CHART_SCRIPT = """
for (const canvas of document.querySelectorAll("canvas[data-chart]")) {
  const {points, start, end, gaps, losses} = JSON.parse(canvas.dataset.chart);
  const limit = points.reduce((max, [, offset]) => Math.max(max, Math.abs(offset)), 1);
  const power = 10 ** Math.floor(Math.log10(limit));
  const bound = Math.ceil(limit / power) * power;
  const span = Math.max(end - start, 1);

  function draw() {
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    const scale = window.devicePixelRatio || 1;
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(height * scale);
    const ctx = canvas.getContext("2d");
    ctx.scale(scale, scale);
    const left = 62, right = width - 18, top = 29, bottom = height - 47;
    const x = time => left + (right - left) * (time - start) / span;
    const y = offset => top + (bottom - top) * (bound - offset) / (2 * bound);
    const axisFormat = new Intl.NumberFormat("en", {maximumFractionDigits: 1});
    const timeUnit = span >= 120 ? 60 : 1;
    ctx.fillStyle = "#a92523";
    ctx.globalAlpha = .14;
    for (const [from, to] of losses) {
      if ((to ?? end) < start) continue;
      const begin = x(Math.max(from, start));
      ctx.fillRect(begin, top, Math.max(2, x(to ?? end) - begin), bottom - top);
    }
    ctx.globalAlpha = 1;
    ctx.font = "12px system-ui";
    ctx.fillStyle = "#344b5b";
    ctx.fillText("Signed offset (ns)", 3, 15);
    ctx.textAlign = "right";
    ctx.textBaseline = "middle";
    for (const offset of [-bound, -bound / 2, 0, bound / 2, bound]) {
      const level = y(offset);
      ctx.strokeStyle = offset === 0 ? "#78909c" : "#dce6ec";
      ctx.beginPath();
      ctx.moveTo(left, level);
      ctx.lineTo(right, level);
      ctx.stroke();
      ctx.fillText(axisFormat.format(offset), left - 8, level);
    }
    ctx.textAlign = "center";
    const tickCount = width < 420 ? 3 : 5;
    for (let i = 0; i <= tickCount; i++) {
      const time = start + span * i / tickCount;
      ctx.fillText(axisFormat.format(time / timeUnit), x(time), bottom + 15);
    }
    ctx.fillText(timeUnit === 60 ? "Elapsed time (min)" : "Elapsed time (s)",
                 (left + right) / 2, height - 9);

    ctx.strokeStyle = "#087c88";
    ctx.fillStyle = "#087c88";
    ctx.lineWidth = 1.25;
    let segmentStart = true, gapIndex = 0;
    ctx.beginPath();
    for (const [time, offset] of points) {
      while (gapIndex < gaps.length && time >= gaps[gapIndex][1]) {
        gapIndex++;
        segmentStart = true;
      }
      if (segmentStart) {
        ctx.moveTo(x(time), y(offset));
        ctx.fillRect(x(time) - 1, y(offset) - 1, 2, 2);
        segmentStart = false;
      } else {
        ctx.lineTo(x(time), y(offset));
      }
    }
    ctx.stroke();
  }
  draw();
  new ResizeObserver(draw).observe(canvas);
  window.addEventListener("beforeprint", draw);
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="*", type=Path,
                        help="unassigned logs (default: logs/*.log beside this script)")
    for key, (label, _, _) in EXPERIMENTS.items():
        parser.add_argument(f"--{key}", metavar="LOG", type=Path, action="append", default=[],
                            help=f"label a capture as {label}")
    parser.add_argument("--out", type=Path, default=Path("ptp_report"), help="output directory")
    parser.add_argument("--settle-seconds", type=float, default=30,
                        help="start of the additional post-startup view (default: 30, 0 disables)")
    args = parser.parse_args()
    if not math.isfinite(args.settle_seconds) or args.settle_seconds < 0:
        parser.error("--settle-seconds must be finite and non-negative")

    inputs = [(path, key) for key in EXPERIMENTS
              for path in getattr(args, key.replace("-", "_"))]
    inputs.extend((path, None) for path in args.logs)
    if not inputs:
        default_logs = Path("logs")
        if not default_logs.is_dir():
            default_logs = Path(__file__).resolve().parent / "logs"
        inputs = [(path, None) for path in sorted(default_logs.glob("*.log"))]
    if not inputs:
        parser.error("no logs found. Pass a ptp4l log path or use an experiment option.")

    try:
        captures = [read_capture(path, experiment) for path, experiment in inputs]
        rows = list(report_rows(captures))
        args.out.mkdir(parents=True, exist_ok=True)
        write_csv_files(args.out, rows, captures, args.settle_seconds)
        report = args.out / "index.html"
        write_html(report, rows, captures, args.settle_seconds)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(f"Analysed {len(captures)} capture(s) and {sum(len(c.samples) for c in captures):,} offsets.")
    print(report.resolve())


if __name__ == "__main__":
    main()

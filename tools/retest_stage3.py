#!/usr/bin/env python3
"""Run the stage 3 retest sequence and write one text report.

The sequence has three steps:
  1. Stage 3 range check: close and open each finger slowly.
  2. Stage 3 hand tracking with the One Euro filter on, with gains
     1.0,1.5,1.4,1.2,1.3 and open trim 0.08.
  3. The same hand tracking run with --filter off.

The report answers three questions in plain lines:
  1. Which fingers hit their limits.
  2. Whether any finger still jitters with the filter on.
  3. How the filtered and unfiltered runs differ.

Examples (Windows PowerShell, from the repo root):
  python tools/retest_stage3.py --port COM3
  python tools/retest_stage3.py --port COM9 --dry-run --no-show
  python tools/retest_stage3.py --sample

No extra packages are needed. It uses only the Python standard library.
"""

import argparse
import os
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
TELEOP = REPO_ROOT / "webcam_teleop" / "teleop.py"
DEFAULT_REPORT_DIR = REPO_ROOT / "docs" / "test-reports"
DEFAULT_GAINS = "1.0,1.5,1.4,1.2,1.3"
DEFAULT_OPEN_TRIM = 0.08
JITTER_THRESHOLD_DEG = 1.0

# Finger name and joint index range (start, end) in Aero Hand joint order.
FINGER_GROUPS = (
    ("thumb", 0, 4),
    ("index", 4, 7),
    ("middle", 7, 10),
    ("ring", 10, 13),
    ("pinky", 13, 16),
)
FINGER_NAMES = tuple(name for name, _, _ in FINGER_GROUPS)

# Same values as AeroHandConstants.joint_upper_limits. Used if the SDK
# import fails, so parsing checks do not need the SDK.
FALLBACK_UPPER_LIMITS = (100.0, 55.0, 90.0, 90.0) + (90.0,) * 12

NUMBER_RE = re.compile(r"^-?\d+(?:\.\d+)?$")
TARGET_RE = re.compile(r"hand=(\S+)\s+target=\[([^\]]*)\]")
JITTER_STATS_RE = re.compile(r"jitter_stats tracked=(\d+) total=(\d+)")
JITTER_FINGER_RE = re.compile(r"jitter finger=(\w+) score=([0-9.]+)")


def upper_limits_by_finger():
    """Return joint upper limits for each finger."""
    limits = list(FALLBACK_UPPER_LIMITS)
    try:
        from aero_open_sdk.aero_hand_constants import AeroHandConstants

        limits = [float(v) for v in AeroHandConstants.joint_upper_limits]
    except Exception:
        pass
    return {name: limits[start:end] for name, start, end in FINGER_GROUPS}


def parse_gains(text):
    """Parse 5 comma separated gains: thumb,index,middle,ring,pinky."""
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if len(parts) != 5:
        raise ValueError(
            "gains need 5 comma separated values: thumb,index,middle,ring,pinky"
        )
    try:
        gains = [float(p) for p in parts]
    except ValueError:
        raise ValueError("gains values must be numbers")
    if any(g <= 0.0 for g in gains):
        raise ValueError("gains values must be positive")
    return gains


def fmt_number(value):
    """Format a number without a needless .0."""
    if abs(value - round(value)) < 1e-6:
        return str(int(round(value)))
    return f"{value:.1f}"


def fmt_values(values):
    return " ".join(fmt_number(v) for v in values)


def parse_range_summary(text):
    """Parse the finger range check summary table from teleop output.

    Returns {finger: {"open": [...], "closed": [...]}}.
    """
    result = {}
    for line in text.splitlines():
        tokens = line.split()
        if len(tokens) < 3 or tokens[0] not in FINGER_NAMES:
            continue
        value_text = tokens[1:]
        if not all(NUMBER_RE.match(token) for token in value_text):
            continue
        values = [float(token) for token in value_text]
        if len(values) % 2 != 0:
            continue
        half = len(values) // 2
        result[tokens[0]] = {
            "open": values[:half],
            "closed": values[half:],
        }
    return result


def parse_jitter_stats(text):
    """Parse jitter stats lines from teleop output."""
    result = {"tracked": None, "total": None, "scores": {}}
    match = JITTER_STATS_RE.search(text)
    if match:
        result["tracked"] = int(match.group(1))
        result["total"] = int(match.group(2))
    for name, score in JITTER_FINGER_RE.findall(text):
        if name in FINGER_NAMES:
            result["scores"][name] = float(score)
    return result


def parse_target_samples(text):
    """Parse target lines from teleop output. Returns [(side, values), ...]."""
    samples = []
    for side, body in TARGET_RE.findall(text):
        try:
            values = [float(v) for v in body.split()]
        except ValueError:
            continue
        if len(values) == 16:
            samples.append((side, values))
    return samples


def tracked_count(stats, samples):
    """Number of frames with a tracked hand."""
    if stats["tracked"] is not None:
        return stats["tracked"]
    return sum(1 for side, _ in samples if side.lower() != "none")


def peak_targets_per_finger(samples):
    """Highest commanded target per finger while the hand was tracked."""
    tracked = [values for side, values in samples if side.lower() != "none"]
    if not tracked:
        return {}
    return {
        name: max(max(values[start:end]) for values in tracked)
        for name, start, end in FINGER_GROUPS
    }


def format_range_table(range_summary):
    """Format the finger stop values as a small table."""
    if not range_summary:
        return "  No finger range table found in the range check output."
    lines = [f"  {'finger':<8} {'open':<20} closed"]
    for name in FINGER_NAMES:
        if name not in range_summary:
            continue
        row = range_summary[name]
        lines.append(
            f"  {name:<8} {fmt_values(row['open']):<20} {fmt_values(row['closed'])}"
        )
    return "\n".join(lines)


def build_answers(runs):
    """Build the plain answer lines for the three report questions."""
    lines = []
    range_summary = parse_range_summary(runs["range_check"]["output"])
    filtered_text = runs["filtered"]["output"]
    unfiltered_text = runs["unfiltered"]["output"]
    samples_on = parse_target_samples(filtered_text)
    samples_off = parse_target_samples(unfiltered_text)
    stats_on = parse_jitter_stats(filtered_text)
    stats_off = parse_jitter_stats(unfiltered_text)
    tracked_on = tracked_count(stats_on, samples_on)
    tracked_off = tracked_count(stats_off, samples_off)

    lines.append("ANSWERS")

    # Question 1.
    lines.append("")
    lines.append("1. Which fingers hit their limits")
    limits = upper_limits_by_finger()
    if not range_summary:
        lines.append("   No finger range table found in the range check output.")
        lines.append("   Check the range check output below for errors.")
    else:
        for name in FINGER_NAMES:
            if name not in range_summary:
                continue
            closed = range_summary[name]["closed"]
            upper = limits[name]
            hit = len(closed) == len(upper) and all(
                abs(a - b) < 0.5 for a, b in zip(closed, upper)
            )
            lines.append(
                f"   {name}: closed command {', '.join(fmt_number(v) for v in closed)}"
                f" | upper limit {', '.join(fmt_number(v) for v in upper)}"
                f" | hit limit: {'yes' if hit else 'no'}"
            )
        lines.append("   These are command values. The tool cannot read the finger")
        lines.append("   position. Look at the hand during the range check. If a")
        lines.append("   finger stops early, lower its gain or open trim.")

    # Question 2.
    lines.append("")
    lines.append("2. Does any finger still jitter with the filter on?")
    if stats_on["tracked"] is not None and stats_on["total"] is not None:
        lines.append(
            f"   Hand tracked in {stats_on['tracked']} of {stats_on['total']}"
            " frames in the filtered run."
        )
    elif tracked_on > 0:
        lines.append(f"   Hand tracked in the filtered run. Frames: {tracked_on}.")
    if tracked_on == 0:
        lines.append("   No hand was tracked in the filtered run. Cannot answer.")
        lines.append("   Keep your hand in the camera view and run again.")
    elif not stats_on["scores"]:
        lines.append("   No jitter score found in the filtered run output.")
        lines.append("   Check the run output below for errors.")
    else:
        lines.append("   Jitter score = median frame-to-frame target jump per")
        lines.append("   finger, in degrees. Lower is better.")
        lines.append(
            f"   Jitter threshold = {JITTER_THRESHOLD_DEG:.1f} deg."
        )
        score_text = ", ".join(
            f"{name} {stats_on['scores'][name]:.2f}"
            for name in FINGER_NAMES
            if name in stats_on["scores"]
        )
        lines.append(f"   Scores with filter on: {score_text}.")
        high = [
            name
            for name in FINGER_NAMES
            if stats_on["scores"].get(name, 0.0) > JITTER_THRESHOLD_DEG
        ]
        if high:
            lines.append(f"   Fingers that still jitter: {', '.join(high)}.")
        else:
            lines.append("   Fingers that still jitter: none.")

    # Question 3.
    lines.append("")
    lines.append("3. How do the filtered and unfiltered runs differ")
    if tracked_on == 0:
        lines.append("   No hand was tracked in the filtered run. Cannot compare.")
    if tracked_off == 0:
        lines.append("   No hand was tracked in the unfiltered run. Cannot compare.")
    if tracked_on > 0 and tracked_off > 0:
        if not stats_on["scores"] or not stats_off["scores"]:
            lines.append("   Missing jitter scores in one run. Cannot compare.")
        else:
            on_scores = [
                stats_on["scores"][name]
                for name in FINGER_NAMES
                if name in stats_on["scores"]
            ]
            off_scores = [
                stats_off["scores"][name]
                for name in FINGER_NAMES
                if name in stats_off["scores"]
            ]
            on_mean = sum(on_scores) / len(on_scores)
            off_mean = sum(off_scores) / len(off_scores)
            lines.append(
                f"   Mean jitter score: filter on {on_mean:.2f} deg,"
                f" filter off {off_mean:.2f} deg."
            )
            if off_mean > 0.0:
                change = (off_mean - on_mean) / off_mean * 100.0
                if change >= 0.0:
                    lines.append(f"   The filter lowers jitter by {change:.0f}%.")
                else:
                    lines.append(
                        f"   The filter raises jitter by {abs(change):.0f}%."
                    )
            for name in FINGER_NAMES:
                if name in stats_on["scores"] and name in stats_off["scores"]:
                    lines.append(
                        f"   {name}: filter on {stats_on['scores'][name]:.2f} deg,"
                        f" filter off {stats_off['scores'][name]:.2f} deg."
                    )
        peaks_on = peak_targets_per_finger(samples_on)
        peaks_off = peak_targets_per_finger(samples_off)
        if peaks_on and peaks_off:
            lines.append(
                "   Peak target per finger, filter on / filter off (degrees):"
            )
            peak_text = ", ".join(
                f"{name} {fmt_number(peaks_on[name])}/{fmt_number(peaks_off[name])}"
                for name in FINGER_NAMES
                if name in peaks_on and name in peaks_off
            )
            lines.append(f"   {peak_text}.")
    return lines


def build_report(
    runs,
    answers,
    generated_at,
    port,
    gains_text,
    open_trim,
    run_seconds,
    dry_run=False,
    sample=False,
):
    """Build the full report text."""
    range_summary = parse_range_summary(runs["range_check"]["output"])
    lines = []
    if sample:
        lines.append("*** SAMPLE REPORT: FAKE DATA, NOT FROM A REAL HAND ***")
        lines.append("")
    lines.append("Aero Hand Open stage 3 retest report")
    lines.append("===================================")
    lines.append(f"Generated: {generated_at}")
    lines.append(f"Port: {port}")
    lines.append(f"Mode: {'DRY RUN, no hand connected' if dry_run else 'real hand'}")
    lines.append(f"Gains (thumb,index,middle,ring,pinky): {gains_text}")
    lines.append(f"Finger open trim: {open_trim:g}")
    lines.append("Filtered run: One Euro filter on (default settings)")
    lines.append("Unfiltered run: --filter off")
    lines.append(f"Run time per hand run: {run_seconds:g} s")
    if sample:
        lines.append("")
        lines.append("All numbers in this file are fake. Do not use them to tune the hand.")
    lines.append("")
    lines.extend(answers)
    lines.append("")
    lines.append("Finger stop values from the range check (command values, degrees)")
    lines.append("-----------------------------------------------------------------")
    lines.append(format_range_table(range_summary))
    lines.append("")
    lines.append("=" * 60)
    lines.append("RUN DETAILS")
    lines.append("=" * 60)
    for key in ("range_check", "filtered", "unfiltered"):
        run = runs[key]
        lines.append("")
        lines.append(run["title"])
        lines.append(f"Command: {run['command']}")
        lines.append(f"Exit code: {run['exit_code']} | Time: {run['seconds']:.1f} s")
        lines.append("-" * 60)
        output = run["output"].rstrip()
        lines.append(output if output else "(no output)")
    lines.append("")
    return "\n".join(lines)


def build_commands(args):
    """Build display and run commands for the three teleop steps."""
    base_args = ["--stage", "3", "--port", str(args.port)]
    dry_args = ["--dry-run"] if args.dry_run else []
    show_args = ["--no-show"] if args.no_show else []
    display_start = ["python", "webcam_teleop/teleop.py"]

    range_args = (
        base_args
        + ["--range-check"]
        + dry_args
        + ["--range-check-time", f"{args.range_check_time:g}"]
    )
    common_run_args = (
        base_args
        + [
            "--finger-gains",
            args.gains,
            "--finger-open-trim",
            f"{args.open_trim:g}",
            "--duration",
            f"{args.run_seconds:g}",
            "--stats",
        ]
        + dry_args
        + show_args
    )
    on_args = common_run_args + ["--filter", "one-euro"]
    off_args = common_run_args + ["--filter", "off"]

    def make(run_args):
        return {
            "display": " ".join(display_start + run_args),
            "run": [sys.executable, "-u", str(TELEOP)] + run_args,
        }

    return {
        "range_check": make(range_args),
        "filtered": make(on_args),
        "unfiltered": make(off_args),
    }


def run_teleop(run_args, timeout):
    """Run one teleop command and capture all output."""
    env = os.environ.copy()
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUNBUFFERED"] = "1"
    start = time.monotonic()
    try:
        proc = subprocess.run(
            run_args,
            cwd=str(REPO_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout,
            env=env,
        )
        return {
            "exit_code": proc.returncode,
            "seconds": time.monotonic() - start,
            "output": proc.stdout or "",
        }
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ""
        if isinstance(output, bytes):
            output = output.decode("utf-8", "replace")
        return {
            "exit_code": "TIMEOUT",
            "seconds": time.monotonic() - start,
            "output": output
            + f"\nRun timed out after {timeout:.0f} s.\n",
        }


def sample_runs(gains_text):
    """Fake run results for the sample report. All numbers are made up."""
    range_output = """Stage 3 range check | port: DRY RUN
Each finger will close, hold, then open slowly.
Watch each finger and note the command value where it stops.
Press Ctrl+C to stop. The hand goes back to open pose.
  thumb close  20% target: 20 11 18 18 0 0 0 0 0 0 0 0 0 0 0 0
  thumb open  100% target: 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0
  index close 100% target: 0 0 0 0 90 90 90 0 0 0 0 0 0 0 0 0
  pinky open  100% target: 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0
Hand set to open pose.

Finger range check summary (command values in degrees):
  finger   open                 closed
  thumb    0 0 0 0              100 55 90 90
  index    0 0 0                90 90 90
  middle   0 0 0                90 90 90
  ring     0 0 0                90 90 90
  pinky    0 0 0                90 90 90
Write down the command value where each finger stops moving.
Use those numbers to set --finger-gains and --finger-open-trim.
"""
    filtered_output = """Stage 3 | port: COM3 | camera: 0
Press q or ESC in the preview window, or Ctrl+C, to quit.
stage=3 hand=Left target=[10 6 8 9 24 20 14 22 18 12 20 16 11 18 15 10]
stage=3 hand=Left target=[12 7 9 10 30 24 18 28 22 15 25 20 14 22 18 12]
stage=3 hand=Left target=[10 6 8 9 26 21 15 24 19 13 21 17 12 19 16 11]
Stopped. Hand set to open pose.
jitter_stats tracked=780 total=802
Jitter score per finger (degrees, lower is better):
jitter finger=thumb score=0.42
jitter finger=index score=0.28
jitter finger=middle score=0.31
jitter finger=ring score=0.35
jitter finger=pinky score=0.40
"""
    unfiltered_output = """Stage 3 | port: COM3 | camera: 0
Press q or ESC in the preview window, or Ctrl+C, to quit.
stage=3 hand=Left target=[13 9 12 13 35 28 20 32 25 18 30 23 16 26 21 14]
stage=3 hand=Left target=[8 5 7 8 22 19 13 20 17 11 19 15 10 17 14 9]
stage=3 hand=Left target=[15 10 13 14 38 30 22 35 27 20 33 25 18 28 23 16]
Stopped. Hand set to open pose.
jitter_stats tracked=776 total=800
Jitter score per finger (degrees, lower is better):
jitter finger=thumb score=2.10
jitter finger=index score=3.40
jitter finger=middle score=2.80
jitter finger=ring score=2.95
jitter finger=pinky score=3.20
"""
    commands = {
        "range_check": "python webcam_teleop/teleop.py --stage 3 --port COM3 --range-check",
        "filtered": (
            "python webcam_teleop/teleop.py --stage 3 --port COM3 --finger-gains "
            f"{gains_text} --finger-open-trim 0.08 --duration 20 --stats --filter one-euro"
        ),
        "unfiltered": (
            "python webcam_teleop/teleop.py --stage 3 --port COM3 --finger-gains "
            f"{gains_text} --finger-open-trim 0.08 --duration 20 --stats --filter off"
        ),
    }
    return {
        "range_check": {
            "title": "Run 1: Stage 3 range check (fake)",
            "command": commands["range_check"],
            "exit_code": 0,
            "seconds": 23.0,
            "output": range_output,
        },
        "filtered": {
            "title": "Run 2: Stage 3 with One Euro filter on (fake)",
            "command": commands["filtered"],
            "exit_code": 0,
            "seconds": 30.5,
            "output": filtered_output,
        },
        "unfiltered": {
            "title": "Run 3: Stage 3 with filter off (fake)",
            "command": commands["unfiltered"],
            "exit_code": 0,
            "seconds": 30.2,
            "output": unfiltered_output,
        },
    }


def build_sample_report(gains_text=DEFAULT_GAINS):
    runs = sample_runs(gains_text)
    answers = build_answers(runs)
    text = build_report(
        runs,
        answers,
        generated_at="2026-01-01 09:00:00 (fake)",
        port="COM3",
        gains_text=gains_text,
        open_trim=DEFAULT_OPEN_TRIM,
        run_seconds=20.0,
        dry_run=False,
        sample=True,
    )
    return text


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Run the stage 3 retest on the Aero Hand and write one text report."
        )
    )
    parser.add_argument(
        "--port", default="COM3",
        help="Serial port for the hand. Default COM3.",
    )
    parser.add_argument(
        "--gains", default=DEFAULT_GAINS,
        help=(
            "Five gains: thumb,index,middle,ring,pinky. "
            f"Default {DEFAULT_GAINS}."
        ),
    )
    parser.add_argument(
        "--open-trim", type=float, default=DEFAULT_OPEN_TRIM,
        help=f"Finger open trim. Default {DEFAULT_OPEN_TRIM}.",
    )
    parser.add_argument(
        "--run-seconds", type=float, default=20.0,
        help="Seconds for each hand tracking run. Default 20.",
    )
    parser.add_argument(
        "--range-check-time", type=float, default=2.0,
        help="Range check: seconds for each close or open move. Default 2.0.",
    )
    parser.add_argument(
        "--report-dir", type=Path, default=DEFAULT_REPORT_DIR,
        help="Folder for the report. Default docs/test-reports.",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Pass --dry-run to teleop. No serial connection.",
    )
    parser.add_argument(
        "--no-show", action="store_true",
        help="Pass --no-show to teleop. No camera preview window.",
    )
    parser.add_argument(
        "--sample", action="store_true",
        help="Write a sample report with fake numbers and exit.",
    )
    args = parser.parse_args()
    if args.sample:
        return args
    try:
        parse_gains(args.gains)
    except ValueError as exc:
        parser.error(str(exc))
    if not (0.0 <= args.open_trim < 1.0):
        parser.error("--open-trim must be in [0, 1)")
    if args.run_seconds <= 0.0:
        parser.error("--run-seconds must be positive")
    if args.range_check_time <= 0.0:
        parser.error("--range-check-time must be positive")
    return args


def main():
    args = parse_args()

    if args.sample:
        args.report_dir.mkdir(parents=True, exist_ok=True)
        path = args.report_dir / "sample-stage3-retest-report.txt"
        path.write_text(build_sample_report(), encoding="utf-8", newline="\n")
        print(f"Sample report saved: {path}")
        return 0

    commands = build_commands(args)
    runs = {}
    titles = {
        "range_check": "Run 1: Stage 3 range check",
        "filtered": "Run 2: Stage 3 with One Euro filter on",
        "unfiltered": "Run 3: Stage 3 with filter off",
    }
    range_timeout = max(60.0, args.range_check_time * 10.0 + 60.0)
    run_timeout = args.run_seconds + 90.0

    print(
        f"Stage 3 retest | port: {args.port} | "
        f"dry run: {'yes' if args.dry_run else 'no'}"
    )
    print(
        "1/3 Range check. Watch each finger. "
        f"Takes about {args.range_check_time * 10.0:.0f} s."
    )
    print(
        "2/3 and 3/3 Hand tracking runs. Keep your hand in view. "
        f"Each run takes {args.run_seconds:g} s."
    )
    print("Press Ctrl+C to stop the whole retest.")
    sys.stdout.flush()

    try:
        print(f"Running: {commands['range_check']['display']}")
        sys.stdout.flush()
        result = run_teleop(commands["range_check"]["run"], range_timeout)
        runs["range_check"] = {"title": titles["range_check"], "command": commands["range_check"]["display"], **result}
        print(f"  exit code: {result['exit_code']} | {result['seconds']:.1f} s")

        print(f"Running: {commands['filtered']['display']}")
        sys.stdout.flush()
        result = run_teleop(commands["filtered"]["run"], run_timeout)
        runs["filtered"] = {"title": titles["filtered"], "command": commands["filtered"]["display"], **result}
        print(f"  exit code: {result['exit_code']} | {result['seconds']:.1f} s")

        print(f"Running: {commands['unfiltered']['display']}")
        sys.stdout.flush()
        result = run_teleop(commands["unfiltered"]["run"], run_timeout)
        runs["unfiltered"] = {"title": titles["unfiltered"], "command": commands["unfiltered"]["display"], **result}
        print(f"  exit code: {result['exit_code']} | {result['seconds']:.1f} s")
    except KeyboardInterrupt:
        print("\nRetest stopped early. Writing the report with the runs done so far.")
        for key in ("range_check", "filtered", "unfiltered"):
            if key not in runs:
                runs[key] = {
                    "title": titles[key],
                    "command": commands[key]["display"],
                    "exit_code": "NOT RUN",
                    "seconds": 0.0,
                    "output": "This run did not start.\n",
                }

    answers = build_answers(runs)
    now = datetime.now()
    report = build_report(
        runs,
        answers,
        generated_at=now.strftime("%Y-%m-%d %H:%M:%S"),
        port=args.port,
        gains_text=args.gains,
        open_trim=args.open_trim,
        run_seconds=args.run_seconds,
        dry_run=args.dry_run,
    )
    args.report_dir.mkdir(parents=True, exist_ok=True)
    path = args.report_dir / f"stage3-retest-{now.strftime('%Y%m%d-%H%M%S')}.txt"
    path.write_text(report, encoding="utf-8", newline="\n")

    print()
    print("\n".join(answers))
    print()
    print(f"Report saved: {path}")
    all_ok = all(runs[key]["exit_code"] == 0 for key in runs)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())

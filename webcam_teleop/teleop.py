#!/usr/bin/env python3
"""Webcam hand tracking teleoperation for Aero Hand Open.

Stages:
  1  open / close only
  2  open / close proportionally (closure maps to joint degrees)
  3  individual fingers + thumb

Examples (from the repo root):
  python webcam_teleop/teleop.py --stage 1 --dry-run
  python webcam_teleop/teleop.py --stage 1 --port COM3
  python webcam_teleop/teleop.py --stage 2 --port COM3
  python webcam_teleop/teleop.py --stage 3 --port COM3
  python webcam_teleop/teleop.py --stage 3 --range-check --port COM3
  python webcam_teleop/teleop.py --stage 3 --range-check --dry-run

Press q or ESC in the preview window, or Ctrl+C in the terminal, to quit.
On quit, the hand moves back to the open pose.
"""

import argparse
import time

import cv2
import numpy as np

from aero_open_sdk.aero_hand import AeroHand
from aero_open_sdk.aero_hand_constants import AeroHandConstants

from control import Smoother, Stage1OpenClose, Stage2Proportional, Stage3Individual
from hand_tracker import HandTracker
from retarget import closure_from_joint_degrees, joint_degrees_from_landmarks

WINDOW_NAME = "Aero Hand Webcam Teleop"

# Finger name and joint index range (start, end) in Aero Hand joint order.
FINGER_GROUPS = (
    ("thumb", 0, 4),
    ("index", 4, 7),
    ("middle", 7, 10),
    ("ring", 10, 13),
    ("pinky", 13, 16),
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Control Aero Hand Open with webcam hand tracking."
    )
    parser.add_argument(
        "--stage", type=int, choices=(1, 2, 3), default=1,
        help="1: open/close, 2: proportional degrees, 3: individual fingers + thumb.",
    )
    parser.add_argument(
        "--port", default=None,
        help="Serial port, e.g. COM3 or /dev/ttyACM0. Auto-detected on Linux if omitted.",
    )
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--camera", type=int, default=0, help="Webcam index.")
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Do not connect to the hand. Show tracked targets only.",
    )
    parser.add_argument(
        "--no-show", action="store_true", help="Do not open the camera preview window."
    )
    parser.add_argument(
        "--alpha", type=float, default=0.25,
        help="Smoothing for --filter ema, 0..1. Higher follows the hand faster.",
    )
    parser.add_argument(
        "--filter", choices=("one-euro", "ema", "off"), default="one-euro",
        help="Jitter filter. one-euro (default): smooth when slow, fast when you "
        "move fast. ema: old exponential smoothing with --alpha. off: no "
        "smoothing.",
    )
    parser.add_argument(
        "--filter-min-cutoff", type=float, default=0.5,
        help="One Euro cutoff in Hz when the hand is still. Lower is smoother.",
    )
    parser.add_argument(
        "--filter-beta", type=float, default=0.05,
        help="One Euro speed response. Higher adds less lag on fast moves.",
    )
    parser.add_argument(
        "--max-rate", type=float, default=300.0,
        help="Max target change in degrees per second.",
    )
    parser.add_argument(
        "--grip-scale", type=float, default=1.0,
        help="Scale all closing angles. 1.0 = full range, 0.5 = half range.",
    )
    parser.add_argument(
        "--open-at", type=float, default=0.1,
        help="Stage 2: closure value that counts as fully open. "
        "Check your open-hand closure in --dry-run and use that value.",
    )
    parser.add_argument(
        "--close-at", type=float, default=0.8,
        help="Stage 2: closure value that counts as fully closed. "
        "Check your fist closure in --dry-run and use that value.",
    )
    parser.add_argument(
        "--finger-gain", type=float, default=1.2,
        help="Stage 3: boost finger curl. 1.0 = no boost. Higher curls more.",
    )
    parser.add_argument(
        "--finger-gains", default=None,
        help="Stage 3: boost each finger as 5 comma-separated values: "
        "thumb,index,middle,ring,pinky. Example: 1.0,1.5,1.4,1.2,1.3. "
        "Overrides --finger-gain.",
    )
    parser.add_argument(
        "--finger-open-trim", type=float, default=0.05,
        help="Stage 3: finger curl below this value (0..1) counts as fully open. "
        "Helps fingers extend all the way. Default 0.05.",
    )
    parser.add_argument(
        "--duration", type=float, default=0.0,
        help="Stop after this many seconds. 0 runs until you quit. "
        "Used by tools/retest_stage3.py.",
    )
    parser.add_argument(
        "--stats", action="store_true",
        help="Print a per finger jitter score on exit. "
        "Used by tools/retest_stage3.py.",
    )
    parser.add_argument(
        "--range-check", action="store_true",
        help="Stage 3: slowly close and open each finger to check its real "
        "mechanical limits, then print a summary. Does not use the camera.",
    )
    parser.add_argument(
        "--range-check-time", type=float, default=2.0,
        help="Range check: seconds for each close or open move. Default 2.0.",
    )
    parser.add_argument(
        "--speed", type=int, default=80,
        help="Servo speed limit, 0..32766. Default is slow and safe.",
    )
    parser.add_argument(
        "--torque", type=int, default=400,
        help="Servo torque limit, 0..1000. Default is gentle.",
    )
    parser.add_argument(
        "--model-complexity", type=int, choices=(0, 1), default=0,
        help="MediaPipe model complexity. 0 is faster, 1 is more accurate.",
    )
    args = parser.parse_args()
    args.finger_gains = parse_finger_gains(parser, args.finger_gains)
    if args.finger_gain <= 0.0:
        parser.error("--finger-gain must be positive")
    if not (0.0 <= args.finger_open_trim < 1.0):
        parser.error("--finger-open-trim must be in [0, 1)")
    if args.filter_min_cutoff <= 0.0:
        parser.error("--filter-min-cutoff must be positive")
    if args.filter_beta < 0.0:
        parser.error("--filter-beta must not be negative")
    if args.range_check and args.stage != 3:
        parser.error("--range-check needs --stage 3")
    if args.range_check_time <= 0.0:
        parser.error("--range-check-time must be positive")
    if args.duration < 0.0:
        parser.error("--duration must not be negative")
    return args


def parse_finger_gains(parser, text):
    """Parse --finger-gains into 5 positive values, or None if not given."""
    if text is None:
        return None
    parts = [p.strip() for p in text.split(",") if p.strip()]
    if len(parts) != 5:
        parser.error(
            "--finger-gains needs 5 comma-separated values: thumb,index,middle,ring,pinky"
        )
    try:
        gains = [float(p) for p in parts]
    except ValueError:
        parser.error("--finger-gains values must be numbers")
    if any(g <= 0.0 for g in gains):
        parser.error("--finger-gains values must be positive")
    return gains


def connect_hand(args):
    """Open the serial port, set gentle servo limits, and open the hand."""
    hand = AeroHand(port=args.port, baudrate=args.baud)
    try:
        for servo_id in range(7):
            hand.set_speed(servo_id, args.speed)
            hand.set_torque(servo_id, args.torque)
            time.sleep(0.01)
        hand.set_joint_positions([0.0] * 16)
    except Exception:
        hand.close()
        raise
    return hand


def make_controller(stage, open_at=0.1, close_at=0.8):
    if stage == 1:
        return Stage1OpenClose()
    if stage == 2:
        return Stage2Proportional(open_at=open_at, close_at=close_at)
    return Stage3Individual()


def initial_target(stage):
    return [0.0] * (16 if stage == 3 else 7)


def format_target(target):
    return " ".join(f"{value:.0f}" for value in target)


def preview_closed():
    """True if the user closed the preview window with its X button."""
    try:
        return cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


def print_range_summary(open_pose, close_pose):
    """Print the open and closed command values for each finger."""
    print("\nFinger range check summary (command values in degrees):")
    print(f"  {'finger':<8} {'open':<20} closed")
    for name, start, end in FINGER_GROUPS:
        open_text = " ".join(f"{open_pose[i]:.0f}" for i in range(start, end))
        close_text = " ".join(f"{close_pose[i]:.0f}" for i in range(start, end))
        print(f"  {name:<8} {open_text:<20} {close_text}")
    print(
        "Write down the command value where each finger stops moving.\n"
        "Use those numbers to set --finger-gains and --finger-open-trim."
    )


def run_range_check(args):
    """Step each finger from open to closed and back, without the camera."""
    open_pose = [0.0] * 16
    close_pose = [float(v) for v in AeroHandConstants.joint_upper_limits]
    out_port = "DRY RUN" if args.dry_run else (args.port or "auto")
    print(
        f"Stage 3 range check | port: {out_port}\n"
        "Each finger will close, hold, then open slowly.\n"
        "Watch each finger and note the command value where it stops.\n"
        "Press Ctrl+C to stop. The hand goes back to open pose."
    )

    hand = None
    try:
        if not args.dry_run:
            hand = connect_hand(args)

        steps = 5
        for name, start, end in FINGER_GROUPS:
            closed = list(open_pose)
            for idx in range(start, end):
                closed[idx] = close_pose[idx]
            for label, from_pose, to_pose in (
                (f"{name} close", open_pose, closed),
                (f"{name} open", closed, open_pose),
            ):
                for step in range(1, steps + 1):
                    frac = step / steps
                    pose = [
                        a + frac * (b - a) for a, b in zip(from_pose, to_pose)
                    ]
                    print(f"  {label:<12} {frac:3.0%} target: {format_target(pose)}")
                    if not args.dry_run:
                        hand.set_joint_positions(pose)
                        time.sleep(args.range_check_time / steps)
                if not args.dry_run:
                    time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nRange check stopped early.")
    finally:
        if hand is not None:
            try:
                hand.set_joint_positions(open_pose)
                time.sleep(0.05)
                hand.close()
            except Exception as exc:
                print(f"Error while closing the hand: {exc}")
            print("Hand set to open pose.")
        print_range_summary(open_pose, close_pose)


def compute_jitter_scores(target_history):
    """Median absolute second difference per finger, in degrees.

    A smooth move has a small second difference. Sensor junk moves up and
    down frame to frame, so its second difference is larger. Uses the worst
    joint of each finger. Lower is better.
    """
    arr = np.asarray(target_history, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < 3:
        return None
    d2 = np.abs(arr[2:] - 2.0 * arr[1:-1] + arr[:-2])
    median = np.median(d2, axis=0)
    return [
        (name, float(np.max(median[start:end])))
        for name, start, end in FINGER_GROUPS
    ]


def print_jitter_stats(target_history, tracked_frames, total_frames):
    """Print jitter scores in a fixed format for tools/retest_stage3.py."""
    print(f"jitter_stats tracked={tracked_frames} total={total_frames}")
    scores = compute_jitter_scores(target_history)
    if scores is None:
        print("jitter_stats no data")
        return
    print("Jitter score per finger (degrees, lower is better):")
    for name, score in scores:
        print(f"jitter finger={name} score={score:.2f}")


def main():
    args = parse_args()

    if args.range_check:
        run_range_check(args)
        return

    tracker = None
    hand = None
    target_history = [] if args.stats else None
    tracked_frames = 0
    try:
        # Open the camera first, so a camera problem never touches the hand.
        tracker = HandTracker(
            camera_index=args.camera, model_complexity=args.model_complexity
        )
        if not args.dry_run:
            hand = connect_hand(args)

        controller = make_controller(args.stage, args.open_at, args.close_at)
        smoother = Smoother(
            alpha=args.alpha,
            max_rate_deg_s=args.max_rate,
            mode=args.filter,
            min_cutoff=args.filter_min_cutoff,
            beta=args.filter_beta,
        )
        smoother.reset(initial_target(args.stage))

        out_port = "DRY RUN" if args.dry_run else (args.port or "auto")
        print(
            f"Stage {args.stage} | port: {out_port} | camera: {args.camera}\n"
            "Press q or ESC in the preview window, or Ctrl+C, to quit."
        )

        last_loop = time.monotonic()
        last_print = 0.0
        loop_start = last_loop

        while True:
            frame, world_landmarks, side, image_landmarks = tracker.read()
            if frame is None:
                print("Camera read failed.")
                break

            now = time.monotonic()
            dt = now - last_loop
            last_loop = now

            lines = [f"Stage {args.stage} | {out_port}"]

            if world_landmarks is not None:
                tracked_frames += 1
                joint_degrees = joint_degrees_from_landmarks(world_landmarks, side)
                closure = closure_from_joint_degrees(joint_degrees)

                if args.stage == 3:
                    target_degrees = joint_degrees_from_landmarks(
                        world_landmarks,
                        side,
                        finger_gain=args.finger_gain,
                        finger_gains=args.finger_gains,
                        finger_open_trim=args.finger_open_trim,
                    )
                    target = controller.update(target_degrees, args.grip_scale)
                else:
                    target = controller.update(closure, args.grip_scale)

                state = "CLOSED" if (args.stage == 1 and controller.is_closed) else ""
                lines.append(f"hand: {side}  closure: {closure:.0%} {state}".strip())
            else:
                # No hand: keep the last target.
                target = smoother.current.tolist()
                lines.append("no hand")

            target = smoother.update(target, dt)

            if target_history is not None:
                target_history.append(target)

            if hand is not None:
                hand.set_joint_positions(target)

            lines.append("target: " + format_target(target))

            if now - last_print > 0.5:
                print(
                    f"stage={args.stage} hand={side} target=[{format_target(target)}]"
                )
                last_print = now

            if not args.no_show:
                tracker.annotate(frame, image_landmarks, lines)
                cv2.imshow(WINDOW_NAME, frame)
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")) or preview_closed():
                    break

            if args.duration > 0.0 and time.monotonic() - loop_start >= args.duration:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if hand is not None:
            try:
                hand.set_joint_positions([0.0] * 16)
                time.sleep(0.05)
                hand.close()
            except Exception as exc:
                print(f"Error while closing the hand: {exc}")
            print("Stopped. Hand set to open pose.")
        elif tracker is not None:
            print("Stopped.")
        if target_history is not None:
            print_jitter_stats(
                target_history, tracked_frames, len(target_history)
            )
        if tracker is not None:
            tracker.release()
            if not args.no_show:
                cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

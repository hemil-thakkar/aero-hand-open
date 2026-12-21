# Webcam hand tracking for Aero Hand Open

Control the Aero Hand Open with your laptop webcam. A MediaPipe hand tracker
measures your hand joint angles, and the robot hand bends to match.

Build it in three stages:

| Stage | What it does | Run |
| --- | --- | --- |
| 1 | Simple open / close. Close your hand into a fist to close the robot hand. | `--stage 1` |
| 2 | Proportional open / close. A half-closed hand makes a half-closed robot hand. | `--stage 2` |
| 3 | Individual fingers and thumb. Each finger follows its own curl. | `--stage 3` |

The tool does not use ROS2. It talks to the hand through the Aero Open SDK
over the USB serial port.

## Setup

Use Python 3.10 to 3.12. From the repository root:

```bash
python -m venv .venv
# Windows:
.venv\Scripts\activate
# Linux / macOS:
source .venv/bin/activate

pip install -r webcam_teleop/requirements.txt
pip install -e sdk
```

The pins in `requirements.txt` match the repo's ROS2 requirements. They keep
MediaPipe and OpenCV on compatible NumPy versions.

## Run

First test the webcam and tracking without the hand. `--dry-run` never opens
the serial port:

```bash
python webcam_teleop/teleop.py --stage 1 --dry-run
```

Then connect the hand. Use your COM port on Windows (for example `COM3`).
On Linux you can omit `--port` to auto-detect.

```bash
python webcam_teleop/teleop.py --stage 1 --port COM3
```

Do stage 1 until it feels smooth. Then do stage 2. Then do stage 3.

Before a stage 3 tuning run, check each finger's real range of motion. This
command does not use the camera. It closes and opens each finger slowly, then
prints the open and closed command values per finger:

```bash
python webcam_teleop/teleop.py --stage 3 --range-check --dry-run
python webcam_teleop/teleop.py --stage 3 --range-check --port COM3
```

Press `q` or `ESC` in the preview window, or `Ctrl+C` in the terminal, to quit.
On quit, the script commands the open pose.

## Stage 3 retest on Windows

Use this command for the stage 3 retest on the real hand.

What to plug in:

- Plug the Aero Hand into a USB port on the PC. Use your COM port (for example `COM3`).
- Power the hand on after you run `Homing` in the setup GUI.
- Keep the webcam connected, and keep your hand in the camera view.

Open PowerShell in the repository root. Activate the virtual environment if it is
not active. Then run one command:

```powershell
.venv\Scripts\Activate.ps1
python tools\retest_stage3.py --port COM3
```

The script runs three steps in order:

1. Stage 3 range check. Watch each finger. It closes and opens each finger slowly.
2. Stage 3 hand tracking with the One Euro filter on, gains
   `1.0,1.5,1.4,1.2,1.3`, and open trim `0.08`.
3. The same hand tracking run with `--filter off`.

Keep your hand in view during both tracking runs. Hold a pose for a few
seconds, then close your hand and move single fingers. Each run takes 20
seconds. Press `Ctrl+C` to stop the whole retest.

The script writes one report here:

`docs\test-reports\stage3-retest-YYYYMMDD-HHMMSS.txt`

The report starts with three plain answers: which fingers hit their limits,
whether any finger still jitters with the filter on, and how the filtered and
unfiltered runs differ. The full output of each run is below the answers.

Test the script without the hand. Use a fake port and dry run:

```powershell
python tools\retest_stage3.py --port COM9 --dry-run --no-show
```

This writes a report with `No hand was tracked` in the answers. It does not
open the serial port.

Run the unit checks for report parsing:

```powershell
python tools\test_retest_stage3.py
```

A sample report with fake numbers is in
`docs\test-reports\sample-stage3-retest-report.txt`.

## Safety

- Run `Homing` in the setup GUI first, or power the hand on after homing.
- The script starts with low servo limits: `--speed 80 --torque 400`, same as
  `sdk/examples/power_grasp.py`. Raise them only when you need more force.
- Keep your fingers clear of the robot hand on the first run.
- When the hand is lost from view, the robot hand holds its last target.
- Use `--grip-scale 0.5` to test at half closing range.

## Stage notes

### Stage 1: open / close

The script measures hand closure from 0 (open) to 1 (fist). It closes the hand
when closure is above 0.6 and opens it below 0.4. The two thresholds stop
flicker near the middle.

The open and closed poses are in `control.py` (`OPEN_POSE_7`, `CLOSED_POSE_7`).
The closed pose is the same as `sdk/examples/power_grasp.py`.

### Stage 2: proportional degrees

Closure maps linearly to joint degrees between `OPEN_POSE_7` and
`CLOSED_POSE_7`. A 50% closed hand gives roughly 50% joint angles.

A real hand often does not measure 0% on open or 100% on a fist. So the
robot hand may stop before full open or full close. Run `--dry-run` and read
two closure values on screen:

- flat, open hand: use that value for `--open-at` (default `0.1`)
- full fist: use that value for `--close-at` (default `0.8`)

For example: `--open-at 0.2 --close-at 0.72`.

### Stage 3: individual fingers and thumb

The angle formulas and the valley/peak calibration values come from the
repo's ROS2 retargeting package (`normalize_default_mediapipe.yaml`). The
script sends all 16 joint angles: 4 for the thumb and 3 for each finger.

If the fingers do not curl all the way, raise `--finger-gain` (default
`1.2`, same boost as the repo's ROS2 retargeting). A value of `1.5` gives more
curl. A value of `1.0` gives no boost. The boost applies to the fingers only,
not the thumb.

If some fingers are strong and others are weak, use `--finger-gains` with 5
comma-separated values: `thumb,index,middle,ring,pinky`. Example:
`--finger-gains 1.0,1.5,1.4,1.2,1.3`. This overrides `--finger-gain`. The
joint limits always cap each joint, so a high gain cannot drive a finger past
its safe limit.

A small curl can stop a finger from extending fully. `--finger-open-trim`
(default `0.05`) treats a finger curl below that value as fully open.

For example: `--finger-gain 1.4 --finger-open-trim 0.08`.

The thumb is the hard part. If the thumb moves too little, too much, or in the
wrong direction, tune the `thumb_*` valley and peak values in
`retarget.py`. Start with `--dry-run` and check the target values on screen.

Stage 3 uses a One Euro filter by default to cut landmark jitter. The filter
smooths hard when your hand is still, and quickly follows fast finger moves.
Use these flags to tune or turn it off:

- `--filter off`: turn smoothing off.
- `--filter ema --alpha 0.25`: use the old fixed smoothing.
- `--filter-min-cutoff 0.8`: less smoothing when still (default `0.5` Hz).
- `--filter-beta 0.08`: less lag on fast moves (default `0.05`).

The dead zone (`1.5` degrees) and the slew-rate limit (`--max-rate 300`) still
apply.

## Useful options

| Option | Default | Use |
| --- | --- | --- |
| `--camera` | `0` | Select another webcam index. |
| `--dry-run` | off | Track the hand, do not connect to the hand. |
| `--no-show` | off | Run without the preview window. |
| `--alpha` | `0.25` | Smoothing for `--filter ema`. Higher follows faster. |
| `--filter` | `one-euro` | Jitter filter: `one-euro`, `ema`, or `off`. |
| `--filter-min-cutoff` | `0.5` | One Euro cutoff in Hz when still. Lower is smoother. |
| `--filter-beta` | `0.05` | One Euro speed response. Higher adds less lag on fast moves. |
| `--max-rate` | `300` | Max joint change in degrees per second. |
| `--grip-scale` | `1.0` | Scale the closing angles. |
| `--open-at` | `0.1` | Stage 2 closure value that counts as fully open. |
| `--close-at` | `0.8` | Stage 2 closure value that counts as fully closed. |
| `--finger-gain` | `1.2` | Stage 3 finger curl boost. Higher curls more. |
| `--finger-gains` | off | Stage 3 boost per finger: `thumb,index,middle,ring,pinky`. Overrides `--finger-gain`. |
| `--finger-open-trim` | `0.05` | Stage 3 curl below this counts as fully open. |
| `--duration` | `0` | Stop after this many seconds. `0` runs until you quit. |
| `--stats` | off | Print a per finger jitter score on exit. |
| `--range-check` | off | Stage 3: slow close/open per finger, then a summary. No camera. |
| `--range-check-time` | `2.0` | Range check: seconds for each close or open move. |
| `--speed` | `80` | Servo speed limit, 0..32766. |
| `--torque` | `400` | Servo torque limit, 0..1000. |
| `--model-complexity` | `0` | `1` gives better tracking, but is slower. |

## Files

- `teleop.py`: main script and command line options.
- `hand_tracker.py`: webcam, MediaPipe, preview drawing.
- `retarget.py`: landmarks to 16 joint angles, and hand closure value.
- `control.py`: stage 1/2/3 controllers, One Euro filter, dead zone, and rate limiting.
- `tools/retest_stage3.py`: one command stage 3 retest and one text report.
- `tools/test_retest_stage3.py`: unit checks for the retest report parsing.

## Troubleshooting

- **Camera does not open**: try `--camera 1`. Close other apps that use the camera.
- **Hand tracking is slow**: keep `--model-complexity 0` and use good lighting.
- **Robot hand does not move**: check the COM port and baud rate (`921600`).
  Try `--dry-run` first to check that tracking works.
- **Robot hand moves too fast**: lower `--speed` or `--max-rate`.
- **MediaPipe install fails**: use Python 3.12 or 3.11. MediaPipe does not support 3.13 or newer.
- **`has no attribute 'solutions'` error**: MediaPipe 0.10.31 and newer removed the old API. Install the pinned version: `pip install -r webcam_teleop\requirements.txt`.

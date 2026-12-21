"""Convert MediaPipe hand landmarks to Aero Hand joint angles.

The landmark handling and angle formulas follow the repo's ROS2 packages:
  - ros2/src/webcam_mocap/webcam_mocap/webcam_mocap.py
  - ros2/src/aero_hand_open_retargeting/aero_hand_open_retargeting/mediapipe_retargeting.py
  - ros2/src/aero_hand_open_retargeting/config/normalize_default_mediapipe.yaml

Joint order (16) is AeroHandConstants.joint_names:
  thumb_cmc_abd, thumb_cmc_flex, thumb_mcp, thumb_ip,
  index_mcp_flex, index_pip, index_dip,
  middle_..., ring_..., pinky_...
"""

import numpy as np

from aero_open_sdk.aero_hand_constants import AeroHandConstants

# Valley = raw angle (radians) for a straight / open joint.
# Peak = raw angle (radians) for a fully bent joint.
# Copied from normalize_default_mediapipe.yaml.
NORMALIZE_MEDIAPIPE = {
    "thumb_cmc_abd": {"valley": 0.0, "peak": 0.705},
    "thumb_cmc_flex": {"valley": 0.51, "peak": 0.956},
    "thumb_mcp": {"valley": 0.0, "peak": 0.70},
    "thumb_ip": {"valley": 0.0, "peak": 0.78},
    "index_mcp_flex": {"valley": 0.708, "peak": 1.20},
    "index_pip": {"valley": 0.02, "peak": 1.57},
    "index_dip": {"valley": 0.25, "peak": 1.57},
    "middle_mcp_flex": {"valley": 0.708, "peak": 1.20},
    "middle_pip": {"valley": 0.02, "peak": 1.57},
    "middle_dip": {"valley": 0.25, "peak": 1.57},
    "ring_mcp_flex": {"valley": 0.708, "peak": 1.20},
    "ring_pip": {"valley": 0.02, "peak": 1.57},
    "ring_dip": {"valley": 0.25, "peak": 1.57},
    "pinky_mcp_flex": {"valley": 0.47, "peak": 1.571},
    "pinky_pip": {"valley": 0.005, "peak": 1.57},
    "pinky_dip": {"valley": 0.24, "peak": 1.36},
}


def align_hand_frame(world_landmarks, side):
    """Translate and rotate landmarks into a palm-aligned frame."""
    lm = np.asarray(world_landmarks, dtype=np.float64)

    # X axis: index MCP -> ring MCP
    x_axis = lm[5] - lm[13]
    x_axis = x_axis / (np.linalg.norm(x_axis) + 1e-9)
    if side == "left":
        x_axis = -x_axis

    # Z axis: wrist -> middle MCP
    z_axis = lm[9] - lm[0]
    z_axis = z_axis / (np.linalg.norm(z_axis) + 1e-9)

    # Y axis
    y_axis = np.cross(z_axis, x_axis)
    y_axis = y_axis / (np.linalg.norm(y_axis) + 1e-9)

    # Re-orthogonalize X axis
    x_axis = np.cross(y_axis, z_axis)
    x_axis = x_axis / (np.linalg.norm(x_axis) + 1e-9)

    rotation = np.array([x_axis, y_axis, z_axis]).T
    return (lm - lm[0]) @ rotation


def expand_landmarks(landmarks):
    """Build 25 keypoints: thumb, then each finger with the wrist as its CMC."""
    return np.array(
        [
            landmarks[0], landmarks[1], landmarks[2], landmarks[3], landmarks[4],
            landmarks[0], landmarks[5], landmarks[6], landmarks[7], landmarks[8],
            landmarks[0], landmarks[9], landmarks[10], landmarks[11], landmarks[12],
            landmarks[0], landmarks[13], landmarks[14], landmarks[15], landmarks[16],
            landmarks[0], landmarks[17], landmarks[18], landmarks[19], landmarks[20],
        ]
    )


def angle_between_three_points(a, b, c):
    """Angle at point b between the segments b->a and b->c, in radians."""
    ba = a - b
    bc = c - b
    denom = np.linalg.norm(ba) * np.linalg.norm(bc)
    if denom < 1e-8:
        return 0.0
    cosine = np.clip(np.dot(ba, bc) / denom, -1.0, 1.0)
    return float(np.arccos(cosine))


def finger_joint_angles(finger_landmarks):
    """Flexion angles [mcp, pip, dip] in radians. 0 = straight."""
    mcp = np.pi - angle_between_three_points(
        finger_landmarks[0], finger_landmarks[1], finger_landmarks[2]
    )
    pip = np.pi - angle_between_three_points(
        finger_landmarks[1], finger_landmarks[2], finger_landmarks[3]
    )
    dip = np.pi - angle_between_three_points(
        finger_landmarks[2], finger_landmarks[3], finger_landmarks[4]
    )
    return [mcp, pip, dip]


def thumb_joint_angles(thumb_landmarks):
    """Thumb angles [cmc_abd, cmc_flex, mcp_flex, ip_flex] in radians."""
    # CMC abduction: angle of the thumb MCP from the horizontal plane.
    a = np.array([thumb_landmarks[2][0], thumb_landmarks[1][1], 0.0])
    b = np.array([thumb_landmarks[1][0], thumb_landmarks[1][1], 0.0])
    c = np.array([thumb_landmarks[2][0], thumb_landmarks[2][1], 0.0])
    cmc_abd = angle_between_three_points(a, b, c)

    cmc_flex = np.pi - angle_between_three_points(
        thumb_landmarks[0], thumb_landmarks[1], thumb_landmarks[2]
    )
    mcp_flex = np.pi - angle_between_three_points(
        thumb_landmarks[1], thumb_landmarks[2], thumb_landmarks[3]
    )
    ip_flex = np.pi - angle_between_three_points(
        thumb_landmarks[2], thumb_landmarks[3], thumb_landmarks[4]
    )
    return [cmc_abd, cmc_flex, mcp_flex, ip_flex]


def raw_joint_angles(world_landmarks, side):
    """Raw 16 joint angles in radians, in Aero Hand joint order."""
    aligned = align_hand_frame(world_landmarks, side)
    full = expand_landmarks(aligned)

    thumb = thumb_joint_angles(full[0:5])
    index = finger_joint_angles(full[5:10])
    middle = finger_joint_angles(full[10:15])
    ring = finger_joint_angles(full[15:20])
    pinky = finger_joint_angles(full[20:25])
    return thumb + index + middle + ring + pinky


# Joint index ranges per finger: thumb (0..3), index (4..6), middle (7..9),
# ring (10..12), pinky (13..15).
FINGER_JOINT_RANGES = ((0, 4), (4, 7), (7, 10), (10, 13), (13, 16))


def _gain_for_joint(idx, finger_gain, finger_gains):
    """Return the curl boost for one joint index."""
    if finger_gains is None:
        # Old behavior: boost the four fingers only, leave the thumb as is.
        return finger_gain if idx >= 4 else 1.0
    for group, (start, end) in enumerate(FINGER_JOINT_RANGES):
        if start <= idx < end:
            return finger_gains[group]
    return 1.0


def normalize_to_aero_degrees(
    raw_joint_radians, finger_gain=1.0, finger_gains=None, finger_open_trim=0.0
):
    """Map raw radians to Aero Hand joint degrees and clamp to joint limits.

    finger_gain: single boost for all fingers (thumb unchanged).
    finger_gains: optional 5 values [thumb, index, middle, ring, pinky].
        Overrides finger_gain. A thumb value of 1.0 leaves the thumb unchanged.
    finger_open_trim: normalized curl (0..1) below this value counts as fully
        open for the four fingers. Helps fingers extend all the way.
    """
    if finger_gain <= 0.0:
        raise ValueError("finger_gain must be positive")
    if finger_gains is not None:
        if len(finger_gains) != len(FINGER_JOINT_RANGES):
            raise ValueError("finger_gains needs 5 values: thumb, index, middle, ring, pinky")
        if any(g <= 0.0 for g in finger_gains):
            raise ValueError("all finger_gains values must be positive")
    if not (0.0 <= finger_open_trim < 1.0):
        raise ValueError("finger_open_trim must be in [0, 1)")

    result = []
    for idx, raw in enumerate(raw_joint_radians):
        name = AeroHandConstants.joint_names[idx]
        cfg = NORMALIZE_MEDIAPIPE[name]
        valley = cfg["valley"]
        peak = cfg["peak"]
        norm01 = float(np.clip((raw - valley) / (peak - valley), 0.0, 1.0))
        gain = _gain_for_joint(idx, finger_gain, finger_gains)
        # Snapping small curl to zero lets the fingers extend fully.
        if idx >= 4 and norm01 < finger_open_trim:
            norm01 = 0.0
        # Boost curl, then clamp. The joint limits below always cap the result.
        if gain != 1.0:
            norm01 = float(np.clip(norm01 * gain, 0.0, 1.0))

        lower = float(AeroHandConstants.joint_lower_limits[idx])
        upper = float(AeroHandConstants.joint_upper_limits[idx])
        result.append(float(np.clip(lower + norm01 * (upper - lower), lower, upper)))
    return result


def joint_degrees_from_landmarks(
    world_landmarks, side, finger_gain=1.0, finger_gains=None, finger_open_trim=0.0
):
    """MediaPipe world landmarks -> 16 Aero Hand joint angles in degrees."""
    return normalize_to_aero_degrees(
        raw_joint_angles(world_landmarks, side),
        finger_gain=finger_gain,
        finger_gains=finger_gains,
        finger_open_trim=finger_open_trim,
    )


def closure_from_joint_degrees(joint_degrees):
    """Scalar hand closure: 0.0 = open hand, 1.0 = closed fist.

    Mean normalized curl of the four fingers (ignores thumb).
    """
    total = 0.0
    count = 0
    for idx in range(4, 16):
        lower = float(AeroHandConstants.joint_lower_limits[idx])
        upper = float(AeroHandConstants.joint_upper_limits[idx])
        span = upper - lower
        if abs(span) < 1e-9:
            continue
        total += (joint_degrees[idx] - lower) / span
        count += 1
    if count == 0:
        return 0.0
    return float(np.clip(total / count, 0.0, 1.0))

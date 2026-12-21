"""Turn hand tracking data into Aero Hand joint targets for each stage.

Stage 1: simple open / close. Binary with hysteresis.
Stage 2: proportional open / close. Closure scalar maps to joint degrees.
Stage 3: individual fingers + thumb. Uses the 16 retargeted joint angles.

Poses for stages 1 and 2 use the compact 7-joint order accepted by
AeroHand.set_joint_positions():
  [thumb_cmc_abd, thumb_cmc_flex, thumb_mcp+ip,
   index, middle, ring, pinky]
"""

import numpy as np

from aero_open_sdk.aero_hand_constants import AeroHandConstants

# Open hand: all joints at 0 degrees.
OPEN_POSE_7 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Closed hand, same pose as sdk/examples/power_grasp.py.
CLOSED_POSE_7 = [100.0, 55.0, 30.0, 60.0, 60.0, 60.0, 60.0]


class Stage1OpenClose:
    """Binary open/close with hysteresis to stop flicker at the threshold."""

    def __init__(self, close_threshold=0.6, open_threshold=0.4):
        if open_threshold >= close_threshold:
            raise ValueError("open_threshold must be less than close_threshold")
        self.close_threshold = close_threshold
        self.open_threshold = open_threshold
        self.is_closed = False

    def update(self, closure, grip_scale=1.0):
        if closure >= self.close_threshold:
            self.is_closed = True
        elif closure <= self.open_threshold:
            self.is_closed = False

        pose = CLOSED_POSE_7 if self.is_closed else OPEN_POSE_7
        return _scale_pose(pose, grip_scale)


class Stage2Proportional:
    """Map hand closure (0..1) linearly to robot joint degrees."""

    def __init__(self, open_at=0.1, close_at=0.8):
        if open_at < 0.0:
            raise ValueError("open_at must not be negative")
        if close_at <= open_at:
            raise ValueError("close_at must be greater than open_at")
        self.open_at = open_at
        self.close_at = close_at

    def update(self, closure, grip_scale=1.0):
        c = (closure - self.open_at) / (self.close_at - self.open_at)
        c = float(np.clip(c, 0.0, 1.0))

        pose = [
            open_v + c * (close_v - open_v)
            for open_v, close_v in zip(OPEN_POSE_7, CLOSED_POSE_7)
        ]
        return _scale_pose(pose, grip_scale)


class Stage3Individual:
    """Use all 16 retargeted joint angles (individual fingers + thumb)."""

    def update(self, joint_degrees, grip_scale=1.0):
        return [
            float(np.clip(value * grip_scale, lower, upper))
            for value, lower, upper in zip(
                joint_degrees,
                AeroHandConstants.joint_lower_limits,
                AeroHandConstants.joint_upper_limits,
            )
        ]


class OneEuroFilter:
    """One Euro filter (Casiez et al. 2012) for a vector of joint angles.

    The cutoff frequency rises when the signal moves fast. Slow signals get
    heavy smoothing (low cutoff, more lag), fast moves get light smoothing
    (high cutoff, little lag).

    min_cutoff: cutoff in Hz when the joint is still. Lower = smoother.
    beta: how much the cutoff rises per degree/second of speed.
    dcutoff: cutoff in Hz for the speed estimate.
    """

    def __init__(self, min_cutoff=0.5, beta=0.05, dcutoff=1.0):
        if min_cutoff <= 0.0 or dcutoff <= 0.0:
            raise ValueError("cutoff frequencies must be positive")
        if beta < 0.0:
            raise ValueError("beta must not be negative")
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.dcutoff = dcutoff
        self.x_prev = None
        self.dx_prev = None

    def reset(self, values):
        self.x_prev = np.asarray(values, dtype=float).copy()
        self.dx_prev = np.zeros_like(self.x_prev)

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2.0 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def update(self, values, dt):
        values = np.asarray(values, dtype=float)
        if self.x_prev is None or self.x_prev.shape != values.shape:
            self.reset(values)
            return self.x_prev.copy()
        dx = (values - self.x_prev) / dt
        a_d = self._alpha(self.dcutoff, dt)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * np.abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * values + (1.0 - a) * self.x_prev
        self.x_prev = x_hat
        self.dx_prev = dx_hat
        return x_hat.copy()


class Smoother:
    """Filter plus dead zone and slew-rate limit on the joint targets.

    mode="one-euro" (default): One Euro filter. Removes landmark jitter when
        the hand is slow, and stays quick on fast finger moves.
    mode="ema": old exponential smoothing with alpha (0..1).
    mode="off": no smoothing, send the target as is.
    """

    MODES = ("one-euro", "ema", "off")

    def __init__(
        self,
        alpha=0.25,
        max_rate_deg_s=300.0,
        deadband_deg=1.5,
        mode="one-euro",
        min_cutoff=0.5,
        beta=0.05,
        dcutoff=1.0,
    ):
        if mode not in self.MODES:
            raise ValueError(f"mode must be one of {self.MODES}")
        if not (0.0 < alpha <= 1.0):
            raise ValueError("alpha must be in (0, 1]")
        if max_rate_deg_s <= 0.0:
            raise ValueError("max_rate_deg_s must be positive")
        if deadband_deg < 0.0:
            raise ValueError("deadband_deg must not be negative")
        self.alpha = alpha
        self.max_rate_deg_s = max_rate_deg_s
        self.deadband_deg = deadband_deg
        self.mode = mode
        self.one_euro = OneEuroFilter(
            min_cutoff=min_cutoff, beta=beta, dcutoff=dcutoff
        )
        self.current = None

    def reset(self, values):
        self.current = np.asarray(values, dtype=float).copy()
        self.one_euro.reset(values)

    def update(self, target, dt):
        target = np.asarray(target, dtype=float)
        if self.current is None or self.current.shape != target.shape:
            self.reset(target)
            return self.current.tolist()

        dt = float(np.clip(dt, 1e-4, 0.1))

        if self.mode == "off":
            self.current = target.copy()
            return self.current.tolist()
        if self.mode == "ema":
            smoothed = self.current + self.alpha * (target - self.current)
        else:
            smoothed = self.one_euro.update(target, dt)

        # Hold still when the filtered target is very close to the pose.
        if np.max(np.abs(smoothed - self.current)) < self.deadband_deg:
            return self.current.tolist()

        max_step = self.max_rate_deg_s * dt
        delta = np.clip(smoothed - self.current, -max_step, max_step)
        self.current = self.current + delta
        return self.current.tolist()


def _scale_pose(pose, grip_scale):
    return [float(np.clip(v * grip_scale, 0.0, 180.0)) for v in pose]

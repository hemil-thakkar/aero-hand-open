"""Webcam hand tracking with MediaPipe Hands.

Returns the raw world landmarks (21 points, meters) for the first detected hand.
The camera frame is mirrored so it feels like a mirror, and the landmark x axis
is negated to undo that mirror (same convention as the repo's ROS2
webcam_mocap node).
"""

import time

import cv2
import mediapipe as mp
import numpy as np


class HandTracker:
    def __init__(
        self,
        camera_index=0,
        model_complexity=0,
        min_detection_confidence=0.6,
        min_tracking_confidence=0.5,
    ):
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera {camera_index}.")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self._wait_for_first_frame(camera_index)

        self.hands = mp.solutions.hands.Hands(
            model_complexity=model_complexity,
            max_num_hands=1,
            min_detection_confidence=min_detection_confidence,
            min_tracking_confidence=min_tracking_confidence,
        )
        self._draw_utils = mp.solutions.drawing_utils
        self._hand_connections = mp.solutions.hands.HAND_CONNECTIONS

    def _wait_for_first_frame(self, camera_index, attempts=10, delay_s=0.1):
        # Some webcams return empty frames just after they open.
        for _ in range(attempts):
            ok, _ = self.cap.read()
            if ok:
                return
            time.sleep(delay_s)
        self.cap.release()
        raise RuntimeError(f"Camera {camera_index} opened but gave no frames.")

    def read(self):
        """Read one frame.

        Returns:
            frame: BGR image, or None if the camera read failed.
            world_landmarks: (21, 3) numpy array in meters, or None.
            side: "left" or "right", or None.
            image_landmarks: MediaPipe normalized landmarks for drawing, or None.
        """
        ok, frame = self.cap.read()
        if not ok:
            return None, None, None, None

        frame = cv2.flip(frame, 1)  # mirror view
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        results = self.hands.process(rgb)

        if not (results.multi_hand_world_landmarks and results.multi_hand_landmarks):
            return frame, None, None, None

        world = results.multi_hand_world_landmarks[0]
        image_landmarks = results.multi_hand_landmarks[0]
        # Negate x to remove the effect of the mirror flip.
        world_landmarks = np.array(
            [[-lm.x, lm.y, lm.z] for lm in world.landmark], dtype=np.float32
        )
        side = None
        if results.multi_handedness:
            side = results.multi_handedness[0].classification[0].label.lower()

        return frame, world_landmarks, side, image_landmarks

    def annotate(self, frame, image_landmarks, lines):
        """Draw landmarks and text lines on the frame."""
        if image_landmarks is not None:
            self._draw_utils.draw_landmarks(
                frame, image_landmarks, self._hand_connections
            )
        for i, line in enumerate(lines):
            cv2.putText(
                frame,
                line,
                (10, 28 + 24 * i),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

    def release(self):
        self.cap.release()
        self.hands.close()

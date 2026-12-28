"""OpenCV + MediaPipe Tasks webcam backend and preview overlay.

OpenCV, MediaPipe and the hand landmarker model are imported lazily so that
mapping, calibration and controller tests run without a camera or model file.
"""

from __future__ import annotations

import argparse
import time
import urllib.request
from pathlib import Path
from typing import Any, Iterable, Optional, Tuple

from hand_following.features import (
    INDEX_MCP,
    INDEX_TIP,
    MIDDLE_MCP,
    PINKY_MCP,
    THUMB_TIP,
    WRIST,
    HandFeatures,
    extract_features,
)

HAND_MODEL_URL = (
    "https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
    "hand_landmarker/float16/1/hand_landmarker.task"
)
HAND_MODEL_PATH = Path(__file__).resolve().parent / "hand_landmarker.task"

CONTROL_COLORS: dict[str, Tuple[int, int, int]] = {
    "BASE": (0, 255, 255),
    "J1": (0, 255, 0),
    "J2": (0, 165, 255),
    "ROLL": (255, 0, 255),
    "GRIP": (255, 255, 0),
}


def ensure_hand_model(path: Path = HAND_MODEL_PATH, url: str = HAND_MODEL_URL) -> Path:
    """Download the MediaPipe hand model once, then reuse the cached file."""
    path = Path(path)
    if path.is_file() and path.stat().st_size > 0:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f"Downloading MediaPipe hand model to {path} ...", flush=True)
    temp = path.with_name(path.name + ".tmp")
    try:
        urllib.request.urlretrieve(url, temp)
        if temp.stat().st_size == 0:
            raise RuntimeError("downloaded hand model is empty")
        temp.replace(path)
    except Exception as error:
        temp.unlink(missing_ok=True)
        raise RuntimeError(
            f"Could not download the hand model from {url}: {error}"
        ) from error
    return path


class CameraBackend:
    """Capture frames, detect hands, and draw the mirrored control preview."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.cv2: Any = None
        self.mp: Any = None
        self.vision: Any = None
        self.cap: Any = None
        self.hands: Any = None
        self.drawing: Any = None
        self._last_timestamp_ms = 0
        self._label_positions: list[Tuple[str, Tuple[int, int, int], int, int]] = []

    def open(self) -> None:
        """Open the camera and build a MediaPipe Tasks hand landmarker."""
        try:
            import cv2
            import mediapipe as mp
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision as mp_vision
        except ImportError as error:
            raise RuntimeError(
                "OpenCV and MediaPipe are required: pip install opencv-python mediapipe"
            ) from error
        self.cv2 = cv2
        self.mp = mp
        self.vision = mp_vision

        model_path = ensure_hand_model(Path(self.args.model), HAND_MODEL_URL)
        options = mp_vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=str(model_path)),
            running_mode=mp_vision.RunningMode.VIDEO,
            num_hands=2,
            min_hand_detection_confidence=self.args.min_detection_confidence,
            min_hand_presence_confidence=self.args.min_detection_confidence,
            min_tracking_confidence=self.args.min_tracking_confidence,
        )
        self.hands = mp_vision.HandLandmarker.create_from_options(options)
        self.drawing = mp_vision.drawing_utils

        self.cap = cv2.VideoCapture(self.args.camera)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera index {self.args.camera}.")

    def close(self) -> None:
        """Release the camera and MediaPipe resources."""
        if self.hands is not None:
            self.hands.close()
            self.hands = None
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        if self.cv2 is not None:
            self.cv2.destroyAllWindows()

    def read_hands(self) -> Tuple[Any, Optional[HandFeatures]]:
        """Read one frame and return the display plus the most confident hand."""
        ok, frame = self.cap.read()
        if not ok:
            return None, None
        self._label_positions = []
        rgb = self.cv2.cvtColor(frame, self.cv2.COLOR_BGR2RGB)
        image = self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb)

        timestamp_ms = time.perf_counter_ns() // 1_000_000
        timestamp_ms = max(timestamp_ms, self._last_timestamp_ms + 1)
        self._last_timestamp_ms = timestamp_ms
        results = self.hands.detect_for_video(image, timestamp_ms)

        best_landmarks = None
        best_feature: Optional[HandFeatures] = None
        for landmarks, handedness in zip(results.hand_landmarks, results.handedness):
            category = handedness[0] if handedness else None
            confidence = float(getattr(category, "score", 0.0))
            label = (
                getattr(category, "category_name", "")
                or getattr(category, "display_name", "")
                or ""
            )
            feature = extract_features(landmarks, confidence, label)
            if best_feature is None or confidence > best_feature.confidence:
                best_feature = feature
                best_landmarks = landmarks

        if best_landmarks is not None and not self.args.no_landmarks:
            self.drawing.draw_landmarks(
                frame,
                best_landmarks,
                self.vision.HandLandmarksConnections.HAND_CONNECTIONS,
            )
            self._draw_control_segments(frame, best_landmarks)

        mirrored = not self.args.no_mirror
        display = self.cv2.flip(frame, 1) if mirrored else frame
        self._draw_labels(display, mirrored)
        return display, best_feature

    def draw_status(self, image: Any, lines: Iterable[str]) -> None:
        """Overlay status lines in the top-left corner of the preview."""
        if image is None:
            return
        for index, line in enumerate(lines):
            self.cv2.putText(
                image, line, (12, 24 + index * 20),
                self.cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1,
                self.cv2.LINE_AA,
            )

    def show(self, window: str, display: Any) -> int:
        """Display one frame and return the pressed key code (``& 0xFF``)."""
        self.cv2.imshow(window, display)
        return int(self.cv2.waitKey(1) & 0xFF)

    def _draw_control_segments(self, frame: Any, landmarks: Any) -> None:
        """Highlight the palm measurements that drive the robot."""
        height, width = frame.shape[:2]

        def point(index: int) -> Tuple[int, int]:
            return int(landmarks[index].x * width), int(landmarks[index].y * height)

        wrist = point(WRIST)
        middle = point(MIDDLE_MCP)
        index = point(INDEX_MCP)
        pinky = point(PINKY_MCP)
        thumb = point(THUMB_TIP)
        index_tip = point(INDEX_TIP)
        centre = (
            (wrist[0] + middle[0] + index[0] + pinky[0]) // 4,
            (wrist[1] + middle[1] + index[1] + pinky[1]) // 4,
        )

        for start, end, label in (
            (wrist, middle, "J2"),
            (index, pinky, "ROLL"),
            (thumb, index_tip, "GRIP"),
        ):
            color = CONTROL_COLORS[label]
            self.cv2.line(frame, start, end, color, 3)
            self._label_positions.append((label, color, end[0] + 6, end[1] - 6))
        self.cv2.circle(frame, centre, 5, CONTROL_COLORS["BASE"], -1)
        self._label_positions.append(("BASE", CONTROL_COLORS["BASE"], centre[0] + 8, centre[1] + 4))
        self._label_positions.append(("J1", CONTROL_COLORS["J1"], centre[0] + 8, centre[1] - 14))

    def _draw_labels(self, image: Any, mirrored: bool) -> None:
        """Draw labels after mirroring so the text stays readable."""
        if image is None:
            return
        height, width = image.shape[:2]
        for text, color, x, y in self._label_positions:
            draw_x = width - 1 - x if mirrored else x
            draw_x = int(max(0, min(width - 1, draw_x)))
            draw_y = int(max(12, min(height - 4, y)))
            self.cv2.putText(
                image, text, (draw_x, draw_y), self.cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (0, 0, 0), 3, self.cv2.LINE_AA,
            )
            self.cv2.putText(
                image, text, (draw_x, draw_y), self.cv2.FONT_HERSHEY_SIMPLEX,
                0.6, color, 1, self.cv2.LINE_AA,
            )

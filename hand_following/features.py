"""Camera-free extraction of hand measurements from 21 MediaPipe landmarks.

Only NumPy is needed here; OpenCV and MediaPipe stay in :mod:`hand_following.camera`
so the mapping and controller can be imported and tested without a camera.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Tuple

import numpy as np

# MediaPipe Hands landmark indices.
WRIST = 0
THUMB_MCP = 2
THUMB_TIP = 4
INDEX_MCP = 5
INDEX_TIP = 8
MIDDLE_MCP = 9
RING_MCP = 13
PINKY_MCP = 17

X_AXIS = np.array([1.0, 0.0, 0.0])


def clamp(value: float, low: float, high: float) -> float:
    """Clamp ``value`` into ``[low, high]``."""
    return max(low, min(high, value))


def wrap_deg(angle: float) -> float:
    """Wrap an angle in degrees into ``[-180, 180)``."""
    return (float(angle) + 180.0) % 360.0 - 180.0


def _unit(vector: np.ndarray) -> np.ndarray:
    """Return a unit vector, or the input unchanged when it is degenerate."""
    value = np.asarray(vector, dtype=float)
    norm = float(np.linalg.norm(value))
    return value / norm if norm > 1e-9 else value


def _as_points(landmarks: Any) -> np.ndarray:
    """Accept MediaPipe landmarks or a plain ``(21, 3)`` array."""
    if isinstance(landmarks, np.ndarray):
        points = landmarks.astype(float)
    else:
        points = np.array(
            [
                [float(getattr(lm, "x", 0.0)),
                 float(getattr(lm, "y", 0.0)),
                 float(getattr(lm, "z", 0.0))]
                for lm in landmarks
            ],
            dtype=float,
        )
    if points.shape != (21, 3):
        raise ValueError(f"Expected 21 hand landmarks, got shape {points.shape}.")
    return points


def palm_center(points: np.ndarray) -> Tuple[float, float]:
    """Normalised image-space centre of the palm."""
    indices = (WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP)
    centre = np.mean(points[list(indices), :2], axis=0)
    return float(centre[0]), float(centre[1])


def apparent_hand_size(points: np.ndarray) -> float:
    """2D wrist-to-middle-MCP span; smaller means the hand is farther away."""
    return float(np.linalg.norm(points[MIDDLE_MCP][:2] - points[WRIST][:2]))


def apparent_hand_size_3d(points: np.ndarray) -> float:
    """3D wrist-to-middle-MCP span, less sensitive to 2D foreshortening."""
    return float(np.linalg.norm(points[MIDDLE_MCP] - points[WRIST]))


def palm_normal(points: np.ndarray) -> Tuple[float, float, float]:
    """3D palm normal from the knuckle line crossed with the palm axis."""
    across = points[INDEX_MCP] - points[PINKY_MCP]
    along = points[MIDDLE_MCP] - points[WRIST]
    normal = np.cross(across, along)
    if float(np.linalg.norm(normal)) < 1e-9:
        normal = np.array([0.0, 0.0, -1.0])
    return tuple(float(value) for value in _unit(normal))


def forearm_axis(points: np.ndarray) -> Tuple[float, float, float]:
    """Approximate forearm axis: wrist toward the middle-finger knuckle."""
    axis = points[MIDDLE_MCP] - points[WRIST]
    if float(np.linalg.norm(axis)) < 1e-9:
        axis = np.array([0.0, -1.0, 0.0])
    return tuple(float(value) for value in _unit(axis))


def pinch_ratio(points: np.ndarray) -> float:
    """Thumb-tip/index-tip distance normalised by hand size."""
    gap = float(np.linalg.norm(points[THUMB_TIP][:2] - points[INDEX_TIP][:2]))
    scale = apparent_hand_size(points)
    if scale < 1e-6:
        return 1.0
    return gap / scale


@dataclass(frozen=True)
class HandFeatures:
    """Per-frame measurements taken from one hand."""

    palm_x: float
    palm_y: float
    size: float
    normal: Tuple[float, float, float]
    axis: Tuple[float, float, float]
    pinch: float
    confidence: float = 0.0
    label: str = ""
    size3d: float | None = None


def extract_features(
    landmarks: Any, confidence: float = 0.0, label: str = ""
) -> HandFeatures:
    """Convert 21 hand landmarks into the values used by the controller."""
    points = _as_points(landmarks)
    palm_x, palm_y = palm_center(points)
    return HandFeatures(
        palm_x=palm_x,
        palm_y=palm_y,
        size=apparent_hand_size(points),
        normal=palm_normal(points),
        axis=forearm_axis(points),
        pinch=pinch_ratio(points),
        confidence=float(confidence),
        label=str(label).lower(),
        size3d=apparent_hand_size_3d(points),
    )


def _average_vector(values: Iterable[Tuple[float, float, float]]) -> Tuple[float, float, float]:
    total = np.zeros(3, dtype=float)
    items = list(values)
    for item in items:
        total += np.asarray(item, dtype=float)
    return tuple(float(value) for value in _unit(total))


def average_features(samples: Iterable[HandFeatures]) -> HandFeatures:
    """Average calibration samples into one neutral hand reference."""
    items = list(samples)
    if not items:
        raise ValueError("Cannot average an empty calibration sample list.")
    labels = [item.label for item in items if item.label]
    label = labels[0] if labels and all(value == labels[0] for value in labels) else ""
    sizes_3d = [item.size3d for item in items if item.size3d is not None]
    return HandFeatures(
        palm_x=sum(item.palm_x for item in items) / len(items),
        palm_y=sum(item.palm_y for item in items) / len(items),
        size=sum(item.size for item in items) / len(items),
        normal=_average_vector(item.normal for item in items),
        axis=_average_vector(item.axis for item in items),
        pinch=sum(item.pinch for item in items) / len(items),
        confidence=sum(item.confidence for item in items) / len(items),
        label=label,
        size3d=sum(sizes_3d) / len(sizes_3d) if sizes_3d else None,
    )


def signed_angle(
    current: Tuple[float, float, float],
    neutral: Tuple[float, float, float],
    axis: Tuple[float, float, float] | np.ndarray,
) -> float:
    """Signed angle in degrees from ``neutral`` to ``current`` about ``axis``."""
    axis_vector = _unit(np.asarray(axis, dtype=float))
    current_vector = np.asarray(current, dtype=float)
    neutral_vector = np.asarray(neutral, dtype=float)
    current_vector -= axis_vector * float(np.dot(current_vector, axis_vector))
    neutral_vector -= axis_vector * float(np.dot(neutral_vector, axis_vector))
    if (
        float(np.linalg.norm(current_vector)) < 1e-9
        or float(np.linalg.norm(neutral_vector)) < 1e-9
    ):
        return 0.0
    current_vector = _unit(current_vector)
    neutral_vector = _unit(neutral_vector)
    cosine = clamp(float(np.dot(neutral_vector, current_vector)), -1.0, 1.0)
    sine = float(np.dot(axis_vector, np.cross(neutral_vector, current_vector)))
    return math.degrees(math.atan2(sine, cosine))

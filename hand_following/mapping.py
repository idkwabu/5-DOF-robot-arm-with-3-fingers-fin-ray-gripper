"""Pure hand-pose to six-joint mapping (direct joint control, no IK).

Display-space palm position sets ``base`` and ``joint1`` absolutely across the
frame; palm-normal tilt and roll offset ``joint2`` and ``gripper_roll`` relative
to the calibrated neutral hand; pinch drives gripper closure.  ``joint3`` is
always recomputed from ``-90 - joint1 - joint2`` so the wrist stem points
straight down in the world frame (the ``joint3="down"`` condition from
:mod:`movements.robot_arm`).  Every joint is clamped to the shared limits in
:mod:`core.robot_contract`.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT, REPO_ROOT / "movements"):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

import robot_arm as arm_kinematics  # noqa: E402
from core.robot_contract import JOINT_LIMITS  # noqa: E402

from hand_following.features import (  # noqa: E402
    HandFeatures,
    X_AXIS,
    clamp,
    signed_angle,
)

JOINTS: Tuple[str, ...] = (
    "base",
    "joint1",
    "joint2",
    "joint3",
    "gripper_roll",
    "gripper",
)

JOINT_RANGES: Dict[str, Tuple[float, float]] = dict(JOINT_LIMITS)

DEFAULT_STATE: Dict[str, float] = {
    "base": 90.0,
    "joint1": 120.0,
    "joint2": -105.0,
    "joint3": -75.0,
    "gripper_roll": 0.0,
    "gripper": 0.5,
}


@dataclass(frozen=True)
class MappingConfig:
    """Tunable absolute position spans, wrist gains and stem-down target."""

    base_min: float = 180.0
    base_max: float = -180.0
    joint1_min: float = 180.0
    joint1_max: float = 0.0
    joint2_gain: float = -1.0
    roll_gain: float = 1.0
    pinch_closed_ratio: float = 0.08
    mirrored: bool = True
    stem_down_angle: float = arm_kinematics.STEM_DOWN_ANGLE_DEG


@dataclass
class Calibration:
    """Neutral hand pose plus the arm pose captured at control start."""

    neutral: Optional[HandFeatures] = None
    baseline: Dict[str, float] = field(default_factory=lambda: DEFAULT_STATE.copy())


def _display_coords(feature: HandFeatures, mirrored: bool) -> Tuple[float, float]:
    """Palm position in display space (post-mirror if the preview is mirrored)."""
    return (1.0 - feature.palm_x if mirrored else feature.palm_x), feature.palm_y


def direct_position_angles(
    feature: HandFeatures, config: MappingConfig
) -> Tuple[float, float]:
    """Map display position to absolute ``(base, joint1)`` angles.

    Display left maps to ``base_min`` and display right to ``base_max`` (so
    right-to-left movement decreases ``base`` by default); display top maps to
    ``joint1_min`` and display bottom to ``joint1_max`` (so up increases
    ``joint1``).
    """
    view_x, view_y = _display_coords(feature, config.mirrored)
    base = clamp(
        config.base_min + view_x * (config.base_max - config.base_min),
        *JOINT_RANGES["base"],
    )
    joint1 = clamp(
        config.joint1_min + view_y * (config.joint1_max - config.joint1_min),
        *JOINT_RANGES["joint1"],
    )
    return base, joint1


def stem_down_joint3(joint1: float, joint2: float, stem_down_angle: float) -> float:
    """Keep the L3 stem pointing straight down: ``joint1 + joint2 + joint3`` fixed."""
    return clamp(
        stem_down_angle - joint1 - joint2,
        *JOINT_RANGES["joint3"],
    )


def wrist_angles(
    feature: HandFeatures,
    calibration: Calibration,
    config: MappingConfig,
) -> Tuple[float, float]:
    """Return absolute ``(joint2, gripper_roll)`` offsets from neutral."""
    if calibration.neutral is None:
        raise ValueError("Cannot map wrist angles before calibration.")
    neutral = calibration.neutral
    pitch = signed_angle(feature.normal, neutral.normal, X_AXIS) * config.joint2_gain
    roll = (
        signed_angle(feature.normal, neutral.normal, feature.axis) * config.roll_gain
    )
    joint2 = clamp(
        calibration.baseline["joint2"] + pitch,
        *JOINT_RANGES["joint2"],
    )
    gripper_roll = clamp(
        calibration.baseline["gripper_roll"] + roll,
        *JOINT_RANGES["gripper_roll"],
    )
    return joint2, gripper_roll


def gripper_closure(
    feature: HandFeatures,
    calibration: Calibration,
    config: MappingConfig,
) -> float:
    """Map thumb-index pinch to normalized closure (0 = open, 1 = closed)."""
    if calibration.neutral is None:
        raise ValueError("Cannot map gripper closure before calibration.")
    open_ratio = calibration.neutral.pinch
    closed_ratio = config.pinch_closed_ratio
    baseline_grip = clamp(
        calibration.baseline["gripper"], *JOINT_RANGES["gripper"]
    )
    if feature.pinch <= closed_ratio:
        gripper = 1.0
    elif open_ratio <= closed_ratio + 1e-6:
        gripper = baseline_grip
    elif feature.pinch <= open_ratio:
        fraction = clamp(
            (feature.pinch - closed_ratio) / (open_ratio - closed_ratio), 0.0, 1.0
        )
        gripper = 1.0 + fraction * (baseline_grip - 1.0)
    else:
        extra = clamp(
            (feature.pinch - open_ratio) / (open_ratio - closed_ratio), 0.0, 1.0
        )
        gripper = baseline_grip * (1.0 - extra)
    return clamp(gripper, *JOINT_RANGES["gripper"])


def map_features_to_pose(
    feature: Optional[HandFeatures],
    calibration: Calibration,
    config: MappingConfig,
    current: Optional[Dict[str, float]] = None,
) -> Dict[str, float]:
    """Map the active hand pose directly to the six joint values.

    A missing hand leaves every joint at ``current`` (or the captured baseline),
    so losing the hand never snaps the arm.  ``base`` and ``joint1`` are absolute
    functions of screen position; ``joint2``, ``gripper_roll`` and ``gripper``
    are offsets from the calibrated neutral hand; ``joint3`` follows the
    stem-down constraint.
    """
    state = dict(current) if current is not None else dict(calibration.baseline)
    if feature is None or calibration.neutral is None:
        return state

    base, joint1 = direct_position_angles(feature, config)
    joint2, roll = wrist_angles(feature, calibration, config)
    state.update(
        {
            "base": base,
            "joint1": joint1,
            "joint2": joint2,
            "joint3": stem_down_joint3(joint1, joint2, config.stem_down_angle),
            "gripper_roll": roll,
            "gripper": gripper_closure(feature, calibration, config),
        }
    )
    return state

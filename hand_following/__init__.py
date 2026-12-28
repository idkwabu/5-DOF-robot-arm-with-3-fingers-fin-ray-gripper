"""Direct-joint palm-pose hand control for DUM-E.

Display position sets ``base`` and ``joint1`` absolutely; wrist tilt and roll
offset ``joint2`` and ``gripper_roll`` relative to a neutral hand; ``joint3``
always follows the stem-down constraint ``joint1 + joint2 + joint3 == -90°``;
pinch drives normalized gripper closure.
"""

from hand_following.controller import HandFollower, Smoother, load_state, write_state_files
from hand_following.features import HandFeatures, average_features, extract_features
from hand_following.mapping import (
    Calibration,
    MappingConfig,
    direct_position_angles,
    gripper_closure,
    map_features_to_pose,
    stem_down_joint3,
    wrist_angles,
)

__all__ = [
    "Calibration",
    "HandFeatures",
    "HandFollower",
    "MappingConfig",
    "Smoother",
    "average_features",
    "direct_position_angles",
    "extract_features",
    "gripper_closure",
    "load_state",
    "map_features_to_pose",
    "stem_down_joint3",
    "write_state_files",
    "wrist_angles",
]

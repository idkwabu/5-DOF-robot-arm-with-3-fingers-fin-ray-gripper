"""CLI entry point for direct-joint palm-pose hand control.

Run with::

    python hand_following/hand_recognition.py --dry-run
    python -m hand_following

The implementation is split into :mod:`hand_following.features` (landmark
measurements), :mod:`hand_following.mapping` (direct joint mapping + stem-down
wrist), :mod:`hand_following.controller` (calibration, smoothing, state writes),
and :mod:`hand_following.camera` (OpenCV/MediaPipe capture and preview).
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
for candidate in (REPO_ROOT, Path(__file__).resolve().parent):
    if str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))

from hand_following.camera import (  # noqa: E402
    CONTROL_COLORS,
    HAND_MODEL_PATH,
    HAND_MODEL_URL,
    CameraBackend,
    ensure_hand_model,
)
from hand_following.controller import (  # noqa: E402
    DEFAULT_RATE_LIMITS,
    JOINTS,
    JOINT_RANGES,
    MIND_STATE_FILE,
    ROOT_STATE_FILE,
    HandFollower,
    Smoother,
    load_state,
    mapping_from_args,
    pose_changed,
    write_state_files,
)
from hand_following.features import (  # noqa: E402
    INDEX_MCP,
    INDEX_TIP,
    MIDDLE_MCP,
    PINKY_MCP,
    RING_MCP,
    THUMB_MCP,
    THUMB_TIP,
    WRIST,
    X_AXIS,
    HandFeatures,
    apparent_hand_size,
    apparent_hand_size_3d,
    average_features,
    clamp,
    extract_features,
    forearm_axis,
    palm_center,
    palm_normal,
    pinch_ratio,
    signed_angle,
    wrap_deg,
)
from hand_following.mapping import (  # noqa: E402
    Calibration,
    DEFAULT_STATE,
    MappingConfig,
    direct_position_angles,
    gripper_closure,
    map_features_to_pose,
    stem_down_joint3,
    wrist_angles,
)

WINDOW = "DUM-E hand control"


def build_parser() -> argparse.ArgumentParser:
    """Build the command-line interface."""
    parser = argparse.ArgumentParser(
        description="Control DUM-E joints directly from palm pose via MediaPipe."
    )
    parser.add_argument("--camera", type=int, default=0, help="Webcam index (default: 0)")
    parser.add_argument(
        "--model", type=Path, default=HAND_MODEL_PATH,
        help=f"MediaPipe hand model path (default: {HAND_MODEL_PATH})",
    )
    parser.add_argument(
        "--state", type=Path, default=ROOT_STATE_FILE,
        help=f"Primary state file (default: {ROOT_STATE_FILE})",
    )
    parser.add_argument(
        "--poll", type=float, default=0.05,
        help="Pose write interval in seconds (default: 0.05 = 20 Hz)",
    )
    parser.add_argument("--ema", type=float, default=0.25, help="Smoothing alpha (default: 0.25)")
    parser.add_argument("--deadband", type=float, default=2.0, help="Ignore changes below this size")
    parser.add_argument(
        "--hand-loss-grace", type=float, default=0.3,
        help="Seconds a hand may vanish before entering hold mode",
    )
    parser.add_argument(
        "--calibration-seconds", type=float, default=3.0,
        help="Neutral wrist/pinch calibration duration (default: 3)",
    )
    parser.add_argument(
        "--base-min", type=float, default=180.0,
        help="Base angle in degrees at display left (default: 180)",
    )
    parser.add_argument(
        "--base-max", type=float, default=-180.0,
        help="Base angle in degrees at display right (default: -180)",
    )
    parser.add_argument(
        "--joint1-min", type=float, default=180.0,
        help="joint1 angle in degrees at display top (default: 180)",
    )
    parser.add_argument(
        "--joint1-max", type=float, default=0.0,
        help="joint1 angle in degrees at display bottom (default: 0)",
    )
    parser.add_argument(
        "--joint2-gain", type=float, default=-1.0,
        help="Wrist bend gain into joint2; negative is the default mapping",
    )
    parser.add_argument(
        "--roll-gain", type=float, default=1.0,
        help="Wrist roll gain into gripper_roll; negative inverts (default: 1.0)",
    )
    parser.add_argument("--pinch-closed-ratio", type=float, default=0.08)
    parser.add_argument("--min-detection-confidence", type=float, default=0.6)
    parser.add_argument("--min-tracking-confidence", type=float, default=0.6)
    parser.add_argument("--swap-hands", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--show-landmarks", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument(
        "--no-mirror", action="store_true", help="Do not flip the camera preview horizontally."
    )
    parser.add_argument(
        "--no-landmarks", action="store_true",
        help="Disable landmark, control-segment, and label overlays.",
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="Print angles instead of writing robot_state.json.",
    )
    return parser


def _validate_args(args: argparse.Namespace) -> Optional[str]:
    if args.poll <= 0:
        return "--poll must be greater than zero."
    if not 0.0 < args.ema <= 1.0:
        return "--ema must be in (0, 1]."
    if args.deadband < 0:
        return "--deadband must not be negative."
    if args.calibration_seconds <= 0:
        return "--calibration-seconds must be greater than zero."
    if args.hand_loss_grace < 0:
        return "--hand-loss-grace must not be negative."
    for low_name, high_name, label in (
        ("base_min", "base_max", "--base-min/--base-max"),
        ("joint1_min", "joint1_max", "--joint1-min/--joint1-max"),
    ):
        low, high = getattr(args, low_name), getattr(args, high_name)
        if not math.isfinite(low) or not math.isfinite(high):
            return f"{label} must be finite."
        if abs(low - high) < 1e-6:
            return f"{label} must differ."
        joint = "joint1" if low_name.startswith("joint1") else "base"
        for value in (low, high):
            limit_low, limit_high = JOINT_RANGES[joint]
            if not limit_low <= value <= limit_high:
                return f"{label} values must be within [{limit_low}, {limit_high}]."
    for name in ("joint2_gain", "roll_gain"):
        if not math.isfinite(getattr(args, name)):
            return f"--{name.replace('_', '-')} must be finite."
    if not 0.0 <= args.pinch_closed_ratio <= 1.0:
        return "--pinch-closed-ratio must be in [0, 1]."
    for name in ("min_detection_confidence", "min_tracking_confidence"):
        value = getattr(args, name)
        if not 0.0 <= value <= 1.0:
            return f"--{name.replace('_', '-')} must be in [0, 1]."
    return None


def calibrate_camera(follower: HandFollower, camera: CameraBackend) -> None:
    """Capture a neutral hand pose for wrist/pinch offsets."""
    samples: list[HandFeatures] = []
    deadline = time.perf_counter() + follower.args.calibration_seconds
    while time.perf_counter() < deadline:
        display, feature = camera.read_hands()
        if display is None:
            raise RuntimeError("Camera stopped during calibration.")
        if feature is not None:
            samples.append(feature)
        remaining = max(0.0, deadline - time.perf_counter())
        camera.draw_status(
            display,
            [
                f"Calibrating neutral wrist/pinch: {remaining:.1f}s",
                "Hold one hand relaxed; base and joint1 follow screen position.",
                "Press q to quit.",
            ],
        )
        if camera.show(WINDOW, display) == ord("q"):
            raise KeyboardInterrupt

    if len(samples) < 3:
        raise RuntimeError(
            "No hand was visible long enough to calibrate; check lighting and framing."
        )
    follower.finish_calibration(samples)


def main(argv: Optional[list[str]] = None) -> int:
    """CLI entry point."""
    args = build_parser().parse_args(argv)
    error = _validate_args(args)
    if error:
        print(error, file=sys.stderr)
        return 2
    follower = HandFollower(args)
    camera = CameraBackend(args)
    try:
        camera.open()
        calibrate_camera(follower, camera)
        print("Control active. Press q in the camera window to stop; space pauses.")
        last_tick = 0.0
        while True:
            display, feature = camera.read_hands()
            if display is None:
                print("Camera stopped.", file=sys.stderr)
                break
            now = time.perf_counter()
            pose = follower.step(feature, now)
            if args.dry_run and now - last_tick >= args.poll:
                last_tick = now
                summary = " ".join(f"{joint}={pose[joint]:7.2f}" for joint in JOINTS)
                print(f"\r{summary}", end="", flush=True)
            camera.draw_status(display, follower.status_lines(pose))
            key = camera.show(WINDOW, display)
            if key == ord("q"):
                break
            if key == ord(" "):
                follower.toggle_pause()
        print()
    except KeyboardInterrupt:
        print("\nStopped.")
    except RuntimeError as error:
        print(f"Hand control error: {error}", file=sys.stderr)
        return 1
    finally:
        camera.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Camera-free tests for the direct-joint hand-following controller."""

from __future__ import annotations

import contextlib
import io
import json
import math
import sys
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hand_following.controller import (  # noqa: E402
    DEFAULT_RATE_LIMITS,
    HandFollower,
    Smoother,
    load_state,
    write_state_files,
)
from hand_following.features import (  # noqa: E402
    INDEX_MCP,
    INDEX_TIP,
    MIDDLE_MCP,
    PINKY_MCP,
    RING_MCP,
    THUMB_TIP,
    WRIST,
    X_AXIS,
    HandFeatures,
    apparent_hand_size,
    apparent_hand_size_3d,
    average_features,
    extract_features,
    palm_center,
    signed_angle,
    wrap_deg,
)
from hand_following.hand_recognition import _validate_args, build_parser  # noqa: E402
from hand_following.mapping import (  # noqa: E402
    DEFAULT_STATE,
    Calibration,
    JOINTS,
    MappingConfig,
    direct_position_angles,
    gripper_closure,
    map_features_to_pose,
    stem_down_joint3,
    wrist_angles,
)


def neutral_feature() -> HandFeatures:
    """A repeatable neutral hand reference."""
    return HandFeatures(
        palm_x=0.5,
        palm_y=0.5,
        size=0.2,
        normal=(0.0, 0.0, -1.0),
        axis=(0.0, -1.0, 0.0),
        pinch=0.6,
        confidence=1.0,
        label="right",
        size3d=0.2,
    )


def calibration_for(feature: HandFeatures) -> Calibration:
    return Calibration(neutral=feature, baseline=DEFAULT_STATE.copy())


def args_for(state: Path, **overrides: object) -> object:
    argv = ["--state", str(state)]
    for key, value in overrides.items():
        argv.extend([f"--{key.replace('_', '-')}", str(value)])
    return build_parser().parse_args(argv)


class HandRecognitionTests(unittest.TestCase):
    def test_default_joint2_gain_reverses_the_previous_wrist_bend_response(self) -> None:
        self.assertEqual(build_parser().parse_args([]).joint2_gain, -1.0)
        self.assertEqual(MappingConfig().joint2_gain, -1.0)

    def test_wrap_deg(self) -> None:
        self.assertAlmostEqual(wrap_deg(181.0), -179.0)
        self.assertAlmostEqual(wrap_deg(-181.0), 179.0)
        self.assertAlmostEqual(wrap_deg(90.0), 90.0)

    def test_signed_angle(self) -> None:
        self.assertAlmostEqual(
            signed_angle((0.0, 1.0, 0.0), (0.0, 0.0, -1.0), X_AXIS), 90.0
        )
        self.assertAlmostEqual(
            signed_angle((0.0, 0.0, -1.0), (0.0, 0.0, -1.0), X_AXIS), 0.0
        )
        self.assertAlmostEqual(
            signed_angle((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, -1.0, 0.0)),
            90.0,
        )

    def test_extract_features(self) -> None:
        points = np.zeros((21, 3), dtype=float)
        points[WRIST] = (0.4, 0.8, 0.0)
        points[INDEX_MCP] = (0.4, 0.45, 0.0)
        points[MIDDLE_MCP] = (0.5, 0.43, 0.02)
        points[RING_MCP] = (0.6, 0.45, 0.0)
        points[PINKY_MCP] = (0.7, 0.5, 0.0)
        points[THUMB_TIP] = (0.42, 0.5, 0.0)
        points[INDEX_TIP] = (0.45, 0.2, 0.0)

        feature = extract_features(points, confidence=0.9, label="Left")

        palm_x, palm_y = palm_center(points)
        self.assertAlmostEqual(feature.palm_x, palm_x)
        self.assertAlmostEqual(feature.palm_y, palm_y)
        self.assertAlmostEqual(feature.size, apparent_hand_size(points))
        self.assertAlmostEqual(feature.size3d or 0.0, apparent_hand_size_3d(points))
        self.assertEqual(feature.label, "left")
        self.assertAlmostEqual(feature.confidence, 0.9)
        self.assertAlmostEqual(np.linalg.norm(feature.normal), 1.0)

    def test_average_features_keeps_neutral_reference(self) -> None:
        first = replace(neutral_feature(), palm_x=0.4, palm_y=0.6, pinch=0.7, size3d=0.18)
        second = replace(neutral_feature(), palm_x=0.6, palm_y=0.4, pinch=0.5, size3d=0.22)
        averaged = average_features([first, second])
        self.assertAlmostEqual(averaged.palm_x, 0.5)
        self.assertAlmostEqual(averaged.palm_y, 0.5)
        self.assertAlmostEqual(averaged.pinch, 0.6)
        self.assertAlmostEqual(averaged.size3d or 0.0, 0.2)
        self.assertEqual(averaged.label, "right")
        self.assertAlmostEqual(np.linalg.norm(averaged.normal), 1.0)

    def test_direct_position_angles_full_limits(self) -> None:
        neutral = neutral_feature()
        config = MappingConfig()
        base, joint1 = direct_position_angles(neutral, config)
        self.assertAlmostEqual(base, 0.0)
        self.assertAlmostEqual(joint1, 90.0)

        left = direct_position_angles(replace(neutral, palm_x=0.9), config)
        right = direct_position_angles(replace(neutral, palm_x=0.1), config)
        self.assertAlmostEqual(left[0], 144.0)
        self.assertAlmostEqual(right[0], -144.0)
        self.assertLess(right[0], left[0])

        top = direct_position_angles(replace(neutral, palm_y=0.1), config)
        bottom = direct_position_angles(replace(neutral, palm_y=0.9), config)
        self.assertAlmostEqual(top[1], 162.0)
        self.assertAlmostEqual(bottom[1], 18.0)
        self.assertGreater(top[1], bottom[1])

    def test_direct_position_angles_mirror_and_custom_spans(self) -> None:
        feature = replace(neutral_feature(), palm_x=0.6)
        mirrored = direct_position_angles(feature, MappingConfig(mirrored=True))
        unmirrored = direct_position_angles(feature, MappingConfig(mirrored=False))
        self.assertAlmostEqual(mirrored[0], 36.0)
        self.assertAlmostEqual(unmirrored[0], -36.0)

        front_arc = MappingConfig(base_min=180.0, base_max=0.0)
        center = direct_position_angles(neutral_feature(), front_arc)
        self.assertAlmostEqual(center[0], 90.0)

    def test_stem_down_joint3_keeps_world_stem_vertical(self) -> None:
        self.assertAlmostEqual(stem_down_joint3(120.0, -105.0, -90.0), -105.0)
        self.assertAlmostEqual(stem_down_joint3(90.0, -105.0, -90.0), -75.0)
        self.assertAlmostEqual(stem_down_joint3(180.0, 100.0, -90.0), -120.0)
        self.assertAlmostEqual(stem_down_joint3(0.0, -120.0, -90.0), 30.0)

    def test_neutral_wrist_keeps_baseline_offsets(self) -> None:
        feature = neutral_feature()
        calibration = calibration_for(feature)
        config = MappingConfig()
        joint2, roll = wrist_angles(feature, calibration, config)
        self.assertAlmostEqual(joint2, DEFAULT_STATE["joint2"])
        self.assertAlmostEqual(roll, DEFAULT_STATE["gripper_roll"])
        self.assertAlmostEqual(
            gripper_closure(feature, calibration, config), DEFAULT_STATE["gripper"]
        )

    def test_wrist_pitch_and_roll_offsets_and_gains(self) -> None:
        feature = neutral_feature()
        calibration = calibration_for(feature)
        config = MappingConfig()

        pitch_radians = math.radians(30.0)
        pitched = replace(
            feature, normal=(0.0, math.sin(pitch_radians), -math.cos(pitch_radians))
        )
        joint2, _ = wrist_angles(pitched, calibration, config)
        self.assertAlmostEqual(joint2, DEFAULT_STATE["joint2"] - 30.0)
        normal = MappingConfig(joint2_gain=1.0)
        joint2_normal, _ = wrist_angles(pitched, calibration, normal)
        self.assertAlmostEqual(joint2_normal, DEFAULT_STATE["joint2"] + 30.0)

        _, roll = wrist_angles(replace(feature, normal=(1.0, 0.0, 0.0)), calibration, config)
        self.assertAlmostEqual(roll, 90.0)
        _, roll_inv = wrist_angles(
            replace(feature, normal=(1.0, 0.0, 0.0)), calibration, MappingConfig(roll_gain=-1.0)
        )
        self.assertAlmostEqual(roll_inv, -90.0)

    def test_gripper_pinch_mapping(self) -> None:
        feature = neutral_feature()
        calibration = calibration_for(feature)
        config = MappingConfig()
        self.assertAlmostEqual(gripper_closure(feature, calibration, config), 0.5)
        self.assertAlmostEqual(
            gripper_closure(replace(feature, pinch=0.08), calibration, config), 1.0
        )
        self.assertLess(
            gripper_closure(replace(feature, pinch=0.7), calibration, config), 0.5
        )

    def test_map_features_to_pose_uses_direct_joints_and_stem_down(self) -> None:
        neutral = neutral_feature()
        calibration = calibration_for(neutral)
        base, joint1 = direct_position_angles(
            replace(neutral, palm_x=0.1, palm_y=0.1), MappingConfig()
        )
        pose = map_features_to_pose(
            replace(neutral, palm_x=0.1, palm_y=0.1), calibration, MappingConfig()
        )
        self.assertAlmostEqual(pose["base"], base)
        self.assertAlmostEqual(pose["joint1"], joint1)
        self.assertAlmostEqual(pose["joint2"], DEFAULT_STATE["joint2"])
        self.assertAlmostEqual(
            pose["joint3"], stem_down_joint3(joint1, pose["joint2"], -90.0)
        )
        self.assertAlmostEqual(pose["joint3"], -120.0)
        self.assertAlmostEqual(pose["gripper_roll"], DEFAULT_STATE["gripper_roll"])
        self.assertAlmostEqual(pose["gripper"], DEFAULT_STATE["gripper"])

    def test_missing_hand_holds_current_pose(self) -> None:
        calibration = calibration_for(neutral_feature())
        current = dict(DEFAULT_STATE)
        current["gripper"] = 0.37
        pose = map_features_to_pose(None, calibration, MappingConfig(), current)
        self.assertEqual(pose, current)

    def test_new_hand_recalibrates(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "robot_state.json"
            state_path.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            args = args_for(state_path)
            follower = HandFollower(args)
            original = neutral_feature()
            replacement = replace(original, label="left")
            follower.finish_calibration([original])

            moved = replace(original, palm_x=0.6)
            follower._update_active(moved, time.perf_counter() + 1.0)
            self.assertEqual(follower.calibration.neutral, original)

            follower._update_active(replacement, time.perf_counter() + 2.0)

        self.assertTrue(follower.active)
        self.assertEqual(follower.active_label, "left")
        self.assertEqual(follower.calibration.neutral, replacement)

    def test_hand_loss_holds_after_grace(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "robot_state.json"
            state_path.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            follower = HandFollower(args_for(state_path))
            follower.finish_calibration([neutral_feature()])
            follower._update_active(None, follower.last_seen + 0.2)
            self.assertTrue(follower.active)
            follower._update_active(None, follower.last_seen + 0.5)
            self.assertFalse(follower.active)

    def test_smoother_rate_limits_with_elapsed_time(self) -> None:
        for dt in (0.05, 0.1):
            smoother = Smoother(DEFAULT_STATE, ema=1.0, deadband=0.0, interval=0.05)
            target = dict(DEFAULT_STATE)
            target["base"] = 170.0
            target["joint1"] = 0.0
            pose = smoother.update(target, dt=dt)
            self.assertAlmostEqual(
                pose["base"],
                DEFAULT_STATE["base"] + min(80.0, DEFAULT_RATE_LIMITS["base"] * dt),
            )
            self.assertAlmostEqual(
                pose["joint1"],
                DEFAULT_STATE["joint1"]
                + max(-120.0, -DEFAULT_RATE_LIMITS["joint1"] * dt),
            )

    def test_smoother_wraps_angles_and_uses_fraction_deadband_for_gripper(self) -> None:
        start = dict(DEFAULT_STATE)
        start["base"] = 179.0
        smoother = Smoother(start, ema=1.0, deadband=2.0, interval=0.05)
        target = dict(start)
        target["base"] = -179.0
        target["gripper"] = 1.0
        pose = smoother.update(target, dt=0.05)
        self.assertGreater(pose["base"], 179.0)
        self.assertAlmostEqual(pose["gripper"], 0.5 + 1.0 * 0.05)

    def test_pause_and_external_state_arbitration(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "robot_state.json"
            state_path.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            follower = HandFollower(args_for(state_path, ema=1.0, deadband=0.0))
            neutral = neutral_feature()
            follower.finish_calibration([neutral])

            follower.toggle_pause()
            self.assertTrue(follower.paused)
            follower.toggle_pause()
            self.assertFalse(follower.paused)
            self.assertIsNone(follower.calibration.neutral)
            follower.step(neutral, now=time.perf_counter() + 0.05)
            self.assertTrue(follower.active)

            external = dict(DEFAULT_STATE)
            external["base"] = 40.0
            state_path.write_text(json.dumps(external), encoding="utf-8")
            follower.step(neutral, now=time.perf_counter() + 0.1)
            self.assertTrue(follower.paused)
            self.assertFalse(follower.active)
            self.assertIn("external", follower.status_note)

            # Resuming after an external change must not immediately re-pause
            # on the same external pose.
            follower.toggle_pause()
            follower.step(neutral, now=time.perf_counter() + 0.15)
            self.assertFalse(follower.paused)
            self.assertTrue(follower.active)

    def test_root_state_takes_precedence_over_mind_mirror(self) -> None:
        import hand_following.controller as controller

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "robot_state.json"
            mind = Path(directory) / "mind" / "robot_state.json"
            root_state = {
                "base": 15.0, "joint1": 25.0, "joint2": 35.0,
                "joint3": -45.0, "gripper_roll": 0.0, "gripper": 0.75,
            }
            root.write_text(json.dumps(root_state), encoding="utf-8")
            mind.parent.mkdir(parents=True, exist_ok=True)
            mind.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            with (
                mock.patch.object(controller, "ROOT_STATE_FILE", root),
                mock.patch.object(controller, "MIND_STATE_FILE", mind),
            ):
                state = load_state(root)
                args = args_for(root, ema=1.0, deadband=0.0)
                follower = HandFollower(args)
                neutral = neutral_feature()
                follower.finish_calibration([neutral])
                moved = replace(neutral, palm_x=0.6, palm_y=0.4)
                pose = follower.step(moved, now=0.1)
        self.assertAlmostEqual(state["base"], 15.0)
        self.assertAlmostEqual(state["joint1"], 25.0)
        self.assertAlmostEqual(state["gripper"], 0.75)
        self.assertFalse(follower.paused)
        self.assertTrue(follower.active)
        self.assertNotAlmostEqual(pose["base"], 15.0, places=3)
        self.assertNotAlmostEqual(pose["joint1"], 25.0, places=3)

    def test_status_lines_show_direct_joint_mode(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "robot_state.json"
            state_path.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            follower = HandFollower(args_for(state_path))
            follower.finish_calibration([neutral_feature()])
            lines = follower.status_lines(follower.smoother.value)
        self.assertTrue(any("direct joint" in line for line in lines))
        self.assertTrue(any("stem down" in line for line in lines))

    def test_controller_writes_at_poll_interval(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state_path = Path(directory) / "robot_state.json"
            state_path.write_text(json.dumps(DEFAULT_STATE), encoding="utf-8")
            args = args_for(state_path, ema=1.0, deadband=0.0, poll=0.05)
            follower = HandFollower(args)
            neutral = neutral_feature()
            follower.finish_calibration([neutral])
            moved = replace(neutral, palm_x=0.6, palm_y=0.4)

            follower.step(moved, now=0.0)
            first = json.loads(state_path.read_text(encoding="utf-8"))
            follower.step(moved, now=0.02)
            second = json.loads(state_path.read_text(encoding="utf-8"))
            follower.step(moved, now=0.06)
            third = json.loads(state_path.read_text(encoding="utf-8"))
        self.assertNotAlmostEqual(first["base"], DEFAULT_STATE["base"], places=3)
        self.assertEqual(second, first)
        self.assertNotEqual(third, second)

    def test_write_state_files(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robot_state.json"
            mirror = Path(directory) / "mind" / "robot_state.json"
            write_state_files(DEFAULT_STATE, path, mirror)
            written = json.loads(path.read_text(encoding="utf-8"))
            mirrored = json.loads(mirror.read_text(encoding="utf-8"))
        self.assertEqual(written, mirrored)
        self.assertAlmostEqual(written["base"], DEFAULT_STATE["base"])
        self.assertEqual(set(written), set(JOINTS))

    def test_load_state_validates_each_joint(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robot_state.json"
            path.write_text(
                json.dumps({"base": 123.0, "joint1": 999.0, "gripper": 40.0}),
                encoding="utf-8",
            )
            state = load_state(path)
        self.assertAlmostEqual(state["base"], 123.0)
        self.assertAlmostEqual(state["joint1"], DEFAULT_STATE["joint1"])
        self.assertAlmostEqual(state["gripper"], 0.6)

    def test_load_state_normalizes_legacy_gripper_percentage(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "robot_state.json"
            path.write_text(
                json.dumps({**DEFAULT_STATE, "gripper": 100.0}),
                encoding="utf-8",
            )
            state = load_state(path)
        self.assertAlmostEqual(state["gripper"], 0.0)

    def test_parser_validation(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            state = Path(directory) / "robot_state.json"
            self.assertIsNone(_validate_args(args_for(state)))
            self.assertIn("--poll", _validate_args(args_for(state, poll=0)) or "")
            self.assertIn(
                "--base-min/--base-max",
                _validate_args(args_for(state, base_min=90, base_max=90)) or "",
            )
            self.assertIn(
                "within",
                _validate_args(args_for(state, joint1_max=200)) or "",
            )
            with contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    args_for(state, joint2_gain="not-a-number")


if __name__ == "__main__":
    unittest.main()

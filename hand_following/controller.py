"""Stateful hand-following controller: calibration, hand tracking and smoothing.

This module owns calibration/rebaselining, deadband + EMA + time-based rate
limiting, hand-loss holding, pause/resume, external-state arbitration, and
atomic pose writes.  It has no OpenCV or MediaPipe dependency, so the whole
control loop can be exercised with synthetic hand features and a fake clock.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import time
from pathlib import Path
from typing import Callable, Dict, Iterable, Optional, Tuple

from core.state_io import PoseRateLimiter, write_pose_files
from core.robot_contract import normalize_gripper_value

from hand_following.features import HandFeatures, average_features, clamp, wrap_deg
from hand_following.mapping import (
    Calibration,
    DEFAULT_STATE,
    JOINTS,
    JOINT_RANGES,
    MappingConfig,
    map_features_to_pose,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
ROOT_STATE_FILE = REPO_ROOT / "robot_state.json"
MIND_STATE_FILE = REPO_ROOT / "mind" / "robot_state.json"

DEFAULT_RATE_LIMITS: Dict[str, float] = {
    "base": 90.0,
    "joint1": 60.0,
    "joint2": 90.0,
    "joint3": 90.0,
    "gripper_roll": 120.0,
    "gripper": 1.0,
}


def load_state(path: Path = ROOT_STATE_FILE) -> Dict[str, float]:
    """Load valid joints from ``path``, falling back to the mind copy and defaults.

    The primary file always wins for a joint it supplies; the mirror only fills
    joints missing or invalid in the primary file.  Letting the mirror overwrite
    the primary would make the controller think another writer changed the pose
    immediately after calibration, triggering a permanent auto-pause.
    """
    state = DEFAULT_STATE.copy()
    primary = Path(path)
    candidates = [primary]
    if primary.resolve() == ROOT_STATE_FILE.resolve():
        candidates.append(MIND_STATE_FILE)
    supplied = set()
    for candidate in candidates:
        try:
            stored = json.loads(candidate.read_text(encoding="utf-8"))
        except (FileNotFoundError, json.JSONDecodeError, OSError):
            continue
        if not isinstance(stored, dict):
            continue
        for joint in JOINTS:
            if joint in supplied:
                continue
            value = stored.get(joint)
            if joint == "gripper":
                value = normalize_gripper_value(value)
            low, high = JOINT_RANGES[joint]
            if (
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                and low <= value <= high
            ):
                state[joint] = float(value)
                supplied.add(joint)
    return state


def write_state_files(
    state: Dict[str, float], primary: Path, mirror: Optional[Path]
) -> None:
    """Atomically write the pose to the primary and optional mirror files."""
    write_pose_files(
        state, JOINTS, primary, mirror,
        temp_suffix=f".tmp.{os.getpid()}",
    )


def pose_changed(a: Dict[str, float], b: Dict[str, float], tolerance: float = 1e-4) -> bool:
    """True when any joint differs by more than ``tolerance``."""
    return any(abs(a[joint] - b[joint]) > tolerance for joint in JOINTS)


def mapping_from_args(args: argparse.Namespace) -> MappingConfig:
    """Build :class:`MappingConfig` from parsed CLI arguments."""
    return MappingConfig(
        base_min=args.base_min,
        base_max=args.base_max,
        joint1_min=args.joint1_min,
        joint1_max=args.joint1_max,
        joint2_gain=args.joint2_gain,
        roll_gain=args.roll_gain,
        pinch_closed_ratio=args.pinch_closed_ratio,
        mirrored=not args.no_mirror,
    )


class Smoother:
    """Deadband, EMA smoothing, and per-joint time-based rate limiting."""

    def __init__(
        self,
        state: Dict[str, float],
        ema: float,
        deadband: float,
        interval: float,
        rate_limits: Optional[Dict[str, float]] = None,
    ) -> None:
        if not 0.0 < ema <= 1.0:
            raise ValueError("ema must be in (0, 1].")
        if interval <= 0:
            raise ValueError("interval must be greater than zero.")
        self.value = {joint: float(state[joint]) for joint in JOINTS}
        self.ema = ema
        self.deadband = deadband
        self.interval = interval
        self.rate_limits = dict(DEFAULT_RATE_LIMITS if rate_limits is None else rate_limits)

    def update(self, target: Dict[str, float], dt: Optional[float] = None) -> Dict[str, float]:
        """Advance one smoothing tick toward ``target`` over ``dt`` seconds."""
        elapsed = self.interval if dt is None else max(0.0, float(dt))
        for joint in JOINTS:
            current = self.value[joint]
            desired = float(target[joint])
            delta = (
                wrap_deg(desired - current)
                if joint in ("base", "gripper_roll")
                else desired - current
            )
            # Joint angles are in degrees; the gripper is a 0..1 fraction, so
            # the degree-sized deadband would freeze it completely.
            deadband = (
                min(self.deadband, 0.01) if joint == "gripper" else self.deadband
            )
            if abs(delta) < deadband:
                continue
            eased = current + self.ema * delta
            step = clamp(
                eased - current,
                -self.rate_limits[joint] * elapsed,
                self.rate_limits[joint] * elapsed,
            )
            low, high = JOINT_RANGES[joint]
            self.value[joint] = clamp(current + step, low, high)
        return dict(self.value)


class HandFollower:
    """Calibration, hand selection, smoothing and state writing for hand control."""

    def __init__(
        self,
        args: argparse.Namespace,
        *,
        clock: Callable[[], float] = time.perf_counter,
        baseline: Optional[Dict[str, float]] = None,
        monitor_external_state: bool = True,
    ) -> None:
        self.args = args
        self._clock = clock
        initial = load_state(args.state) if baseline is None else dict(baseline)
        self.monitor_external_state = monitor_external_state
        self.calibration = Calibration(baseline=initial)
        self.smoother = Smoother(initial, args.ema, args.deadband, args.poll)
        self.mapping = mapping_from_args(args)
        self.rate_limiter = PoseRateLimiter(args.poll)

        self.active = False
        self.paused = False
        self.active_label = ""
        self.previous_feature: Optional[HandFeatures] = None
        self.last_seen = 0.0
        self.last_written: Dict[str, float] = dict(self.smoother.value)
        self._last_own_payload: Dict[str, float] = dict(initial)
        self._last_step: Optional[float] = None
        self.status_note = ""

    # -- calibration ----------------------------------------------------
    def finish_calibration(
        self,
        samples: Iterable[HandFeatures],
        *,
        baseline: Optional[Dict[str, float]] = None,
    ) -> None:
        """Adopt averaged samples as neutral for wrist/pinch at the current arm pose."""
        neutral = average_features(samples)
        current = load_state(self.args.state) if baseline is None else dict(baseline)
        self.calibration.baseline = current
        self.calibration.neutral = neutral
        self.smoother.value = dict(current)
        self.last_written = dict(current)
        self._last_own_payload = dict(current)
        self.rate_limiter.reset()
        self.active = True
        self.paused = False
        self.active_label = neutral.label
        self.previous_feature = neutral
        self.last_seen = self._clock()
        self._last_step = None
        self.status_note = ""

    def toggle_pause(self) -> None:
        """Pause into hold, or resume with a rebaseline on the next hand frame."""
        if self.paused:
            self.paused = False
            self.active = False
            self.calibration.neutral = None
            self.calibration.baseline = dict(self.smoother.value)
            self.status_note = "awaiting neutral hand"
        else:
            self.paused = True
            self.active = False
            self.calibration.neutral = None
            self.previous_feature = None
            self.status_note = "paused"

    # -- hand tracking --------------------------------------------------
    def _looks_like_new_hand(
        self, previous: HandFeatures, feature: HandFeatures
    ) -> bool:
        """Detect a hand swap when MediaPipe did not provide usable labels."""
        jump = math.hypot(
            feature.palm_x - previous.palm_x, feature.palm_y - previous.palm_y
        )
        size_ratio = max(feature.size, 1e-4) / max(previous.size, 1e-4)
        return jump > 0.35 or size_ratio < 0.6 or size_ratio > 1.7

    def _rebaseline(self, feature: HandFeatures) -> None:
        """Treat the newly selected hand as neutral at the current arm pose."""
        self.calibration.baseline = dict(self.smoother.value)
        self.calibration.neutral = feature
        self.active_label = feature.label

    def _update_active(self, feature: Optional[HandFeatures], now: float) -> None:
        if self.paused:
            return
        if feature is None:
            if self.active and now - self.last_seen > self.args.hand_loss_grace:
                self.active = False
                self.previous_feature = None
            return
        label_changed = bool(
            self.active_label and feature.label and feature.label != self.active_label
        )
        unlabeled_swap = bool(
            self.active
            and not self.active_label
            and not feature.label
            and self.previous_feature is not None
            and self._looks_like_new_hand(self.previous_feature, feature)
        )
        if not self.active or label_changed or unlabeled_swap:
            self._rebaseline(feature)
        self.active = True
        self.previous_feature = feature
        self.last_seen = now

    # -- external state arbitration ------------------------------------
    def _read_external_state(self) -> Optional[Dict[str, float]]:
        """Return the valid joint values currently stored in the state file."""
        try:
            stored = json.loads(Path(self.args.state).read_text(encoding="utf-8"))
        except (FileNotFoundError, json.JSONDecodeError, OSError):
            return None
        if not isinstance(stored, dict):
            return None
        values: Dict[str, float] = {}
        for joint in JOINTS:
            value = stored.get(joint)
            if joint == "gripper":
                value = normalize_gripper_value(value)
            low, high = JOINT_RANGES[joint]
            if (
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and math.isfinite(value)
                and low <= value <= high
            ):
                values[joint] = float(value)
        return values or None

    def _pause_for_external_state(self, external: Dict[str, float]) -> None:
        """Adopt an externally written pose as the new baseline and pause.

        Adopting the external pose also updates ``_last_own_payload`` so that
        pressing space resumes cleanly instead of immediately re-triggering the
        same external-change pause on the next frame.
        """
        self.paused = True
        self.active = False
        self.calibration.neutral = None
        self.previous_feature = None
        self.smoother.value = dict(external)
        self.last_written = dict(external)
        self._last_own_payload = dict(external)
        self.calibration.baseline = dict(external)
        self.status_note = "external state change (press space)"

    # -- main step ------------------------------------------------------
    def step(
        self, feature: Optional[HandFeatures], now: Optional[float] = None
    ) -> Dict[str, float]:
        """Advance the controller one frame and optionally write the new pose."""
        timestamp = self._clock() if now is None else float(now)
        dt = (
            self.args.poll
            if self._last_step is None
            else clamp(timestamp - self._last_step, 0.0, 0.25)
        )
        self._last_step = timestamp

        if self.monitor_external_state:
            external = self._read_external_state()
            if external is not None and pose_changed(external, self._last_own_payload, 1e-3):
                self._pause_for_external_state(external)
                return dict(self.smoother.value)

        self._update_active(feature, timestamp)
        active_feature = feature if self.active else None
        target = map_features_to_pose(
            active_feature,
            self.calibration,
            self.mapping,
            self.smoother.value,
        )
        pose = self.smoother.update(target, dt)
        if (
            not self.args.dry_run
            and self.rate_limiter.should_write(timestamp)
            and pose_changed(pose, self.last_written)
        ):
            mirror = (
                MIND_STATE_FILE
                if Path(self.args.state).resolve() == ROOT_STATE_FILE.resolve()
                else None
            )
            try:
                write_state_files(pose, self.args.state, mirror)
            except RuntimeError as error:
                self.status_note = str(error)
            else:
                self.last_written = dict(pose)
                self._last_own_payload = dict(pose)
        return pose

    def status_lines(self, pose: Dict[str, float]) -> Tuple[str, ...]:
        """Short HUD lines describing the current controller state."""
        hand = (
            "paused" if self.paused
            else "tracking " + self.active_label if self.active else "hold"
        )
        lines = [
            "q = quit | space = pause/resume",
            f"hand: {hand} | mode: direct joint (stem down)",
            f"base={pose['base']:.1f} j1={pose['joint1']:.1f} "
            f"j2={pose['joint2']:.1f} j3={pose['joint3']:.1f}",
            f"roll={pose['gripper_roll']:.1f} grip={pose['gripper']:.3f}",
        ]
        if self.status_note:
            lines.append(self.status_note)
        return tuple(lines)

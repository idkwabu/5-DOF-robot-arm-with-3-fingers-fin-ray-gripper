"""Thread-safe trajectory recorder and CSV import/export for Dum-E.

Works across every Dum-E mode (Command, Joint angles, XYZ target, Keyboard,
Hand following, and Pick & place) by subscribing to ``core.simulation_bridge``
events.  Importing this module never touches hardware or writes files.
"""

from __future__ import annotations

import csv
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

FRAME_CSV_COLUMNS: tuple[str, ...] = (
    "frame", "time_s", "event_type", "source", "waypoint",
    "Base", "J1", "J2", "J3", "Roll", "Closure",
)
WAYPOINT_CSV_COLUMNS: tuple[str, ...] = (
    "Waypoint", "Base", "J1", "J2", "J3", "Roll", "Closure",
)
DEFAULT_SESSIONS_DIR = Path(__file__).resolve().parent / "sessions"


@dataclass(frozen=True)
class TrajectorySample:
    """One recorded joint-space pose sample."""

    frame: int
    time_s: float
    event_type: str
    source: str
    waypoint: str
    base: float
    joint1: float
    joint2: float
    joint3: float
    roll: float
    closure: float


def _extract_pose(
    pose: Mapping[str, Any],
) -> tuple[float, float, float, float, float, float]:
    return (
        float(pose["base"]),
        float(pose["joint1"]),
        float(pose["joint2"]),
        float(pose["joint3"]),
        float(pose["gripper_roll"]),
        float(pose["gripper"]),
    )


def _pose_close(a: TrajectorySample, b: TrajectorySample, tol: float = 0.001) -> bool:
    return (
        abs(a.base - b.base) <= tol
        and abs(a.joint1 - b.joint1) <= tol
        and abs(a.joint2 - b.joint2) <= tol
        and abs(a.joint3 - b.joint3) <= tol
        and abs(a.roll - b.roll) <= tol
        and abs(a.closure - b.closure) <= tol
    )


class TrajectoryRecorder:
    """Collects bridge pose events into an ordered list of samples."""

    def __init__(self, record_events: Iterable[str] | None = None) -> None:
        self._lock = threading.Lock()
        self._recording = False
        self._start_time: float | None = None
        self._samples: list[TrajectorySample] = []
        self._record_events = frozenset(
            record_events if record_events is not None else ("pose", "frame", "waypoint")
        )

    @property
    def recording(self) -> bool:
        with self._lock:
            return self._recording

    @property
    def count(self) -> int:
        with self._lock:
            return len(self._samples)

    def start(self, clear: bool = True) -> None:
        with self._lock:
            if clear:
                self._samples.clear()
                self._start_time = None
            self._recording = True

    def stop(self) -> list[TrajectorySample]:
        with self._lock:
            self._recording = False
            return list(self._samples)

    def clear(self) -> None:
        with self._lock:
            self._samples.clear()
            self._start_time = None

    def samples(self) -> list[TrajectorySample]:
        with self._lock:
            return list(self._samples)

    def record_message(
        self, payload: Mapping[str, Any]
    ) -> TrajectorySample | None:
        """Record a validated ``core.simulation_bridge`` payload if active."""
        event_type = str(payload.get("event_type", ""))
        if event_type not in self._record_events:
            return None
        pose = payload.get("pose_deg")
        if not isinstance(pose, Mapping):
            return None

        try:
            base, j1, j2, j3, roll, closure = _extract_pose(pose)
        except (KeyError, TypeError, ValueError):
            return None

        raw_source = payload.get("source")
        if isinstance(raw_source, str) and raw_source.strip():
            source = raw_source.strip()
        elif event_type in ("frame", "waypoint"):
            source = "pick_place"
        else:
            source = "gui"

        waypoint_name = ""
        wp_info = payload.get("waypoint")
        if event_type == "waypoint" and isinstance(wp_info, Mapping):
            name = wp_info.get("name")
            if isinstance(name, str):
                waypoint_name = name.strip()
        elif event_type == "pose":
            label = payload.get("action") or payload.get("label")
            if isinstance(label, str):
                waypoint_name = label.strip()

        timestamp = payload.get("timestamp_unix")
        if isinstance(timestamp, (int, float)):
            now = float(timestamp)
        else:
            now = time.time()

        with self._lock:
            if not self._recording:
                return None
            if self._start_time is None:
                self._start_time = now
            sample = TrajectorySample(
                frame=len(self._samples),
                time_s=max(0.0, now - self._start_time),
                event_type=event_type,
                source=source,
                waypoint=waypoint_name,
                base=base,
                joint1=j1,
                joint2=j2,
                joint3=j3,
                roll=roll,
                closure=closure,
            )
            self._samples.append(sample)
            return sample


def summarize_waypoints(
    samples: Sequence[TrajectorySample],
) -> list[tuple[str, float, float, float, float, float, float]]:
    """Build compact waypoint/action rows matching the report table schema.

    - All ``waypoint`` events are included (e.g., ``Home``, ``Hover-pick``,
      ``Descend``, ``Close``, ``Lift``, ``Hover-drop``, ``Open``).
    - ``pose`` events from non-pick-and-place modes are included using their
      action label (or ``source``) whenever the pose changes.
    - If a session contains only ``frame`` rows with no waypoint/pose markers,
      the first and last samples are returned.
    """
    rows: list[tuple[str, float, float, float, float, float, float]] = []
    last_pose_sample: TrajectorySample | None = None

    for sample in samples:
        if sample.event_type == "waypoint":
            label = sample.waypoint or "Waypoint"
            rows.append((
                label, sample.base, sample.joint1, sample.joint2,
                sample.joint3, sample.roll, sample.closure,
            ))
            last_pose_sample = sample
            continue
        if sample.event_type != "pose":
            continue
        if last_pose_sample is not None and _pose_close(sample, last_pose_sample):
            continue
        label = sample.waypoint or sample.source or "Pose"
        rows.append((
            label, sample.base, sample.joint1, sample.joint2,
            sample.joint3, sample.roll, sample.closure,
        ))
        last_pose_sample = sample

    if not rows and samples:
        endpoints = (
            (samples[0],)
            if len(samples) == 1
            else (samples[0], samples[-1])
        )
        for sample in endpoints:
            label = sample.waypoint or sample.source or "Pose"
            rows.append((
                label, sample.base, sample.joint1, sample.joint2,
                sample.joint3, sample.roll, sample.closure,
            ))

    return rows


def export_frames_csv(
    samples: Sequence[TrajectorySample],
    path: Path | str,
    *,
    precision: int = 4,
) -> Path:
    """Write every recorded sample/frame to a CSV file."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    fmt = "{:." + str(precision) + "f}"
    with target.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(FRAME_CSV_COLUMNS)
        for sample in samples:
            writer.writerow([
                sample.frame,
                f"{sample.time_s:.4f}",
                sample.event_type,
                sample.source,
                sample.waypoint,
                fmt.format(sample.base),
                fmt.format(sample.joint1),
                fmt.format(sample.joint2),
                fmt.format(sample.joint3),
                fmt.format(sample.roll),
                f"{sample.closure:.4f}",
            ])
    return target


def export_waypoints_csv(
    samples: Sequence[TrajectorySample],
    path: Path | str,
    *,
    angle_decimals: int = 1,
    closure_decimals: int = 2,
) -> Path:
    """Write summary rows matching ``Waypoint,Base,J1,J2,J3,Roll,Closure``."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    angle_fmt = "{:." + str(angle_decimals) + "f}"
    closure_fmt = "{:." + str(closure_decimals) + "f}"
    rows = summarize_waypoints(samples)
    with target.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(WAYPOINT_CSV_COLUMNS)
        for label, base, j1, j2, j3, roll, closure in rows:
            writer.writerow([
                label,
                angle_fmt.format(base),
                angle_fmt.format(j1),
                angle_fmt.format(j2),
                angle_fmt.format(j3),
                angle_fmt.format(roll),
                closure_fmt.format(closure),
            ])
    return target


def load_samples_csv(path: Path | str) -> list[TrajectorySample]:
    """Load samples from a previously exported frames CSV (or waypoints CSV)."""
    source_path = Path(path)
    samples: list[TrajectorySample] = []
    with source_path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for idx, row in enumerate(reader):
            base = float(row.get("Base", row.get("base", 0.0)))
            j1 = float(row.get("J1", row.get("joint1", 0.0)))
            j2 = float(row.get("J2", row.get("joint2", 0.0)))
            j3 = float(row.get("J3", row.get("joint3", 0.0)))
            roll = float(row.get("Roll", row.get("roll", row.get("gripper_roll", 0.0))))
            closure = float(
                row.get("Closure", row.get("closure", row.get("gripper", 0.0)))
            )
            frame = int(row["frame"]) if "frame" in row and row["frame"] != "" else idx
            time_s = (
                float(row["time_s"])
                if "time_s" in row and row["time_s"] != ""
                else float(idx)
            )
            event_type = row.get("event_type") or "waypoint"
            source = row.get("source") or "csv"
            waypoint = row.get("waypoint") or row.get("Waypoint") or ""
            samples.append(TrajectorySample(
                frame=frame,
                time_s=time_s,
                event_type=event_type,
                source=source,
                waypoint=waypoint,
                base=base,
                joint1=j1,
                joint2=j2,
                joint3=j3,
                roll=roll,
                closure=closure,
            ))
    return samples


def samples_from_pick_place(
    pick_xy: tuple[float, float],
    drop_xy: tuple[float, float],
    *,
    ball_radius: float | None = None,
    joint3: float | str = "auto",
    home_base: float = 0.0,
    frames_per_move: int | None = None,
    dwell_frames: int = 2,
) -> list[TrajectorySample]:
    """Generate ``TrajectorySample`` rows offline from ``movements.pick_place``."""
    from movements import pick_place as pp
    from movements import robot_arm as ra

    radius = pp.BALL_RADIUS_MM if ball_radius is None else float(ball_radius)
    fpm = ra.VIZ_ANIM_FRAMES if frames_per_move is None else int(frames_per_move)
    config = ra.DEFAULT_CONFIG
    home = ra.JointAngles(
        float(home_base),
        ra.HOME_ANGLES.joint1,
        ra.HOME_ANGLES.joint2,
        ra.HOME_ANGLES.joint3,
        ra.HOME_ANGLES.joint4,
    )

    def ik(
        x: float,
        y: float,
        z: float,
        *,
        joint2_up: bool = True,
        joint3: float | str = "auto",
        opening: float | None = 0.0,
        gripper_roll: float = 0.0,
    ) -> ra.JointAngles:
        return ra.solve_ik_limited(
            x, y, z,
            config=config,
            joint2_up=joint2_up,
            joint3=joint3,
            opening=opening,
            gripper_roll=gripper_roll,
        )

    def fk(angles: ra.JointAngles, opening: float | None) -> ra.CartesianPoint:
        return ra.forward_kinematics(
            angles.theta_base,
            angles.joint1,
            angles.joint2,
            angles.joint3,
            config=config,
            opening=opening,
            gripper_roll=angles.joint4,
        )

    waypoints = pp.build_sequence(
        pick_xy,
        drop_xy,
        ik=ik,
        home_angles=home,
        ball_radius=radius,
        joint3=joint3,
        config=config,
    )
    spawn_pt = ra.CartesianPoint(
        pick_xy[0], pick_xy[1], pp.PICK_PLANE.surface_z + radius
    )
    drop_pt = ra.CartesianPoint(
        drop_xy[0], drop_xy[1], pp.DROP_ZONE.surface_z + radius
    )
    frames = pp.build_frames(
        waypoints,
        spawn_pt,
        drop_pt,
        fk,
        frames_per_move=fpm,
        dwell_frames=dwell_frames,
        ball_radius=radius,
        config=config,
    )

    dt_s = ra.VIZ_ANIM_FRAME_MS / 1000.0
    wp_index = 0
    samples: list[TrajectorySample] = []
    for idx, frame in enumerate(frames):
        is_waypoint = frame.pose is not None and wp_index < len(waypoints)
        wp_name = waypoints[wp_index].name if is_waypoint else ""
        if is_waypoint:
            wp_index += 1
        samples.append(TrajectorySample(
            frame=idx,
            time_s=idx * dt_s,
            event_type="waypoint" if is_waypoint else "frame",
            source="pick_place",
            waypoint=wp_name,
            base=frame.angles.theta_base,
            joint1=frame.angles.joint1,
            joint2=frame.angles.joint2,
            joint3=frame.angles.joint3,
            roll=frame.angles.joint4,
            closure=frame.opening,
        ))
    return samples


def export_bundle(
    samples: Sequence[TrajectorySample],
    output_dir: Path | str | None = None,
    *,
    x_axis: str = "frame",
    mark_actions: bool = False,
    y_limits: tuple[float, float] = (-180.0, 180.0),
    dpi: int = 200,
) -> dict[str, Path]:
    """Export ``frames.csv``, ``waypoints.csv``, and ``trajectory.png`` together."""
    from .plotter import plot_trajectory

    if output_dir is None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        target_dir = DEFAULT_SESSIONS_DIR / f"session_{stamp}"
    else:
        target_dir = Path(output_dir)
    target_dir.mkdir(parents=True, exist_ok=True)

    frames_path = export_frames_csv(samples, target_dir / "frames.csv")
    waypoints_path = export_waypoints_csv(samples, target_dir / "waypoints.csv")
    plot_path = plot_trajectory(
        samples,
        target_dir / "trajectory.png",
        x_axis=x_axis,
        mark_actions=mark_actions,
        y_limits=y_limits,
        dpi=dpi,
    )
    return {
        "dir": target_dir,
        "frames_csv": frames_path,
        "waypoints_csv": waypoints_path,
        "plot_png": plot_path,
    }


_DEFAULT_RECORDER: TrajectoryRecorder | None = None
_BRIDGE_UNSUBSCRIBE: Any = None


def default_recorder() -> TrajectoryRecorder:
    """Return the shared recorder used by ``core.simulation_bridge`` listeners."""
    global _DEFAULT_RECORDER
    if _DEFAULT_RECORDER is None:
        _DEFAULT_RECORDER = TrajectoryRecorder()
    return _DEFAULT_RECORDER


def attach_to_bridge() -> bool:
    """Idempotently subscribe the shared recorder to bridge events."""
    global _BRIDGE_UNSUBSCRIBE
    from core.simulation_bridge import subscribe

    if _BRIDGE_UNSUBSCRIBE is None:
        _BRIDGE_UNSUBSCRIBE = subscribe(default_recorder().record_message)
    return True


def detach_from_bridge() -> None:
    """Remove the shared recorder's bridge subscription when the GUI closes."""
    global _BRIDGE_UNSUBSCRIBE
    if _BRIDGE_UNSUBSCRIBE is not None:
        _BRIDGE_UNSUBSCRIBE()
        _BRIDGE_UNSUBSCRIBE = None

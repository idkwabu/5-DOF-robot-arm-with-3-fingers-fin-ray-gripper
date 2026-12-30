"""Shared trajectory recording, CSV export, and plotting for Dum-E.

Captures every pose published through ``core.simulation_bridge`` (manual,
command, joint angles, XYZ target, keyboard, hand following, and pick-and-place)
and also supports offline pick-and-place generation via ``graphing.plot_trajectory``.
"""

from .plotter import plot_trajectory
from .recorder import (
    FRAME_CSV_COLUMNS,
    WAYPOINT_CSV_COLUMNS,
    TrajectoryRecorder,
    TrajectorySample,
    attach_to_bridge,
    default_recorder,
    detach_from_bridge,
    export_bundle,
    export_frames_csv,
    export_waypoints_csv,
    load_samples_csv,
    samples_from_pick_place,
    summarize_waypoints,
)

__all__ = [
    "FRAME_CSV_COLUMNS",
    "WAYPOINT_CSV_COLUMNS",
    "TrajectoryRecorder",
    "TrajectorySample",
    "attach_to_bridge",
    "default_recorder",
    "detach_from_bridge",
    "export_bundle",
    "export_frames_csv",
    "export_waypoints_csv",
    "load_samples_csv",
    "plot_trajectory",
    "samples_from_pick_place",
    "summarize_waypoints",
]

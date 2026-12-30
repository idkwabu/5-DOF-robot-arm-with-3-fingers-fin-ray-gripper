"""CLI for plotting Dum-E joint trajectories and exporting CSV files.

Examples
--------
Plot from any recorded session CSV (mixed actions/modes):
    python -m graphing.plot_trajectory --input graphing/sessions/demo/frames.csv --x-axis time --output graphing/output/trajectory.png

Generate an offline pick-and-place trajectory with both CSVs and plot:
    python -m graphing.plot_trajectory --pick 400 -200 --drop 400 100 --x-axis frame --output graphing/output/trajectory.png --frames-csv graphing/output/frames.csv --waypoints-csv graphing/output/waypoints.csv
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

from movements import pick_place as pp
from movements import robot_arm as ra

from .plotter import plot_trajectory
from .recorder import (
    export_frames_csv,
    export_waypoints_csv,
    load_samples_csv,
    samples_from_pick_place,
)


def build_parser() -> argparse.ArgumentParser:
    """Plot Dum-E joint-angle trajectories and export frame/waypoint CSV files."""
    parser = argparse.ArgumentParser(
        description="Plot Dum-E joint-angle trajectories and export frame/waypoint CSV files."
    )
    parser.add_argument(
        "--input", type=Path, default=None,
        help="Path to a recorded frames.csv or waypoints.csv file.",
    )
    parser.add_argument(
        "--pick", type=float, nargs=2, metavar=("X", "Y"),
        default=(400.0, -200.0),
        help="Pick XY position in mm for offline pick-and-place generation.",
    )
    parser.add_argument(
        "--drop", type=float, nargs=2, metavar=("X", "Y"),
        default=(pp.DROP_ZONE.center_x, pp.DROP_ZONE.center_y),
        help="Drop XY position in mm for offline pick-and-place generation.",
    )
    parser.add_argument(
        "--ball-radius", type=float, default=pp.BALL_RADIUS_MM,
        help="Ball radius in mm for offline generation.",
    )
    parser.add_argument(
        "--joint3", choices=("auto", "down"), default="auto",
        help="Joint 3 mode for offline pick-and-place generation.",
    )
    parser.add_argument(
        "--home-base", type=float, default=0.0,
        help="Home base angle in degrees (0 for ra.HOME_ANGLES, 90 for mind.DEFAULT_STATE).",
    )
    parser.add_argument(
        "--frames-per-move", type=int, default=ra.VIZ_ANIM_FRAMES,
        help="Interpolated frames per move for offline generation.",
    )
    parser.add_argument(
        "--dwell-frames", type=int, default=2,
        help="Dwell frames per waypoint for offline generation.",
    )
    parser.add_argument(
        "--x-axis", choices=("frame", "time"), default="frame",
        help="Horizontal axis for the plot: 'frame' or 'time' (seconds).",
    )
    parser.add_argument(
        "--mark-actions", action="store_true",
        help="Draw subtle vertical dashed lines at waypoint/action markers.",
    )
    parser.add_argument(
        "--dpi", type=int, default=200,
        help="Output image resolution (DPI).",
    )
    parser.add_argument(
        "--output", type=Path, default=Path("graphing/output/trajectory.png"),
        help="Output PNG path.",
    )
    parser.add_argument(
        "--frames-csv", type=Path, default=None,
        help="Optional output path for the full frame/sample CSV.",
    )
    parser.add_argument(
        "--waypoints-csv", type=Path, default=None,
        help="Optional output path for the summary waypoint CSV (Waypoint,Base,J1,J2,J3,Roll,Closure).",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.input is not None:
        samples = load_samples_csv(args.input)
    else:
        samples = samples_from_pick_place(
            (args.pick[0], args.pick[1]),
            (args.drop[0], args.drop[1]),
            ball_radius=args.ball_radius,
            joint3=args.joint3,
            home_base=args.home_base,
            frames_per_move=args.frames_per_move,
            dwell_frames=args.dwell_frames,
        )

    plot_path = plot_trajectory(
        samples,
        args.output,
        x_axis=args.x_axis,
        mark_actions=args.mark_actions,
        dpi=args.dpi,
    )
    print(f"Saved plot: {plot_path} ({len(samples)} samples, x-axis={args.x_axis})")

    if args.frames_csv is not None:
        frames_path = export_frames_csv(samples, args.frames_csv)
        print(f"Saved frames CSV: {frames_path}")
    if args.waypoints_csv is not None:
        waypoints_path = export_waypoints_csv(samples, args.waypoints_csv)
        print(f"Saved waypoints CSV: {waypoints_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

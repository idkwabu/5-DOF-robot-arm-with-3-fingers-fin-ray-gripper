"""Matplotlib joint-angle trajectory plotter matching ``trajectory.png`` style.

Uses ``Figure`` + ``FigureCanvasAgg`` directly so plotting works safely in
headless CLI runs and inside the Tk GUI without mutating pyplot backends.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence

from matplotlib.axes import Axes
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from .recorder import TrajectorySample

SERIES: tuple[tuple[str, str], ...] = (
    ("base", "base"),
    ("joint1", "joint1"),
    ("joint2", "joint2"),
    ("joint3", "joint3"),
    ("roll", "roll"),
)

_NICE_MULTIPLES = (1.0, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0)


def _nice_step(target: float) -> float:
    """Return the closest 1/2/2.5/3/4/5/6/8/10 × 10ⁿ step to ``target``."""
    if target <= 0.0 or not math.isfinite(target):
        return 1.0
    exponent = math.floor(math.log10(target))
    scale = 10.0 ** exponent
    return min(
        (multiple * scale for multiple in _NICE_MULTIPLES),
        key=lambda step: abs(math.log(step / target)),
    )


def _uniform_limit_ticks(
    low: float, high: float, approx_count: int = 6
) -> list[float]:
    """Uniform ticks that always include both ends of ``(low, high)``."""
    span = high - low
    if span <= 0.0:
        return [low]
    rough_step = _nice_step(span / max(1, approx_count))
    intervals = max(1, int(round(span / rough_step)))
    step = span / intervals
    return [low + i * step for i in range(intervals + 1)]


def _square_grid_x_ticks(
    ax: Axes, y_step: float, y_span: float, *, integer_step: bool
) -> None:
    """Space x ticks so grid cells are approximately square in display pixels.

    The axes aspect ratio is left untouched; only the major tick spacing is
    chosen to match the pixel size of the fixed y grid step.
    """
    bbox = ax.get_window_extent()
    x_min, x_max = ax.get_xlim()
    x_span = x_max - x_min
    if x_span <= 0.0 or y_span <= 0.0 or bbox.width <= 0.0 or bbox.height <= 0.0:
        return

    desired = y_step * (x_span / y_span) * (bbox.height / bbox.width)
    if integer_step:
        desired = max(1.0, round(desired))
    step = _nice_step(desired)
    if integer_step:
        step = max(1.0, round(step))

    tolerance = 1e-9 * max(1.0, abs(step))
    value = math.ceil((x_min - tolerance) / step) * step
    ticks: list[float | int] = []
    while value <= x_max + tolerance:
        clean = 0.0 if abs(value) < tolerance else value
        ticks.append(int(clean) if integer_step else clean)
        value += step
    if ticks:
        ax.set_xticks(ticks)


def plot_trajectory(
    samples: Sequence[TrajectorySample],
    output_path: Path | str,
    *,
    x_axis: str = "frame",
    mark_actions: bool = False,
    y_limits: tuple[float, float] = (-180.0, 180.0),
    figsize: tuple[float, float] = (10.0, 4.2),
    dpi: int = 200,
) -> Path:
    """Render joint angle trajectories to a PNG image.

    Parameters
    ----------
    samples:
        Ordered list of ``TrajectorySample`` entries.
    output_path:
        Destination image path.
    x_axis:
        Either ``"frame"`` or ``"time"`` (seconds).
    mark_actions:
        When True, draw subtle vertical dashed lines at waypoint/action rows.
    y_limits:
        Vertical angle range in degrees; defaults to ``(-180, 180)``.
    """
    axis_mode = str(x_axis).strip().lower()
    if axis_mode not in ("frame", "time"):
        raise ValueError(f"Unsupported x_axis {x_axis!r}; expected 'frame' or 'time'.")

    target = Path(output_path)
    target.parent.mkdir(parents=True, exist_ok=True)

    figure = Figure(figsize=figsize, dpi=dpi)
    FigureCanvasAgg(figure)
    ax = figure.add_subplot(111)

    if samples:
        if axis_mode == "time":
            xs = [sample.time_s for sample in samples]
            x_label = "time (s)"
        else:
            xs = [sample.frame for sample in samples]
            x_label = "frame"

        for attr, label in SERIES:
            ys = [getattr(sample, attr) for sample in samples]
            ax.plot(xs, ys, label=label, linewidth=1.6)

        if mark_actions:
            for x_val, sample in zip(xs, samples):
                if sample.event_type == "waypoint" or sample.waypoint:
                    ax.axvline(
                        x_val, color="#9ca3af", linestyle="--",
                        linewidth=0.7, alpha=0.55,
                    )
    else:
        x_label = "time (s)" if axis_mode == "time" else "frame"

    y_low, y_high = float(y_limits[0]), float(y_limits[1])
    ax.set_xlabel(x_label)
    ax.set_ylabel("angle (deg)")
    ax.set_ylim(y_low, y_high)
    y_ticks = _uniform_limit_ticks(y_low, y_high)
    ax.set_yticks(y_ticks)
    y_step = y_ticks[1] - y_ticks[0] if len(y_ticks) > 1 else (y_high - y_low)
    ax.grid(True, color="#d1d5db", linewidth=0.7, alpha=0.75)
    ax.legend(
        loc="upper center", ncol=5, frameon=True, framealpha=0.92,
        edgecolor="#d1d5db",
    )
    figure.tight_layout()
    figure.canvas.draw()
    _square_grid_x_ticks(
        ax, y_step, y_high - y_low,
        integer_step=(axis_mode == "frame"),
    )
    figure.tight_layout()
    figure.savefig(target, dpi=dpi)
    return target

"""Shared one-second animation state machine for the Tk arm windows."""
from __future__ import annotations

import time
import tkinter as tk
from typing import Any, Callable, Optional

from gui.view_limits import origin_centered_limits, zoom_limits

ANIMATION_DURATION_MS = 1000.0
ANIMATION_FPS = 60
# Include both the start and end samples for the configured frame interval.
ANIMATION_FRAMES = round(ANIMATION_DURATION_MS * ANIMATION_FPS / 1000.0) + 1


def prepare(
    owner: Any,
    goal: Any,
    opening: Optional[float],
    target: Any,
    from_opening: Optional[float],
    start: Any,
    *,
    interpolate_joints: Callable[..., tuple],
    interpolate_opening: Callable[..., tuple],
    limits_for_frames: Callable[..., Any],
) -> None:
    """Build frames, openings and stable view limits for one move."""
    config = owner.cfg
    target_opening = config.gripper_opening if opening is None else opening
    if from_opening is None:
        from_opening = target_opening
    start_angles = start if start is not None else (
        getattr(owner, "_current_angles", None)
        or getattr(owner, "_angles", None)
        or goal
    )
    owner._anim_frames = interpolate_joints(start_angles, goal, ANIMATION_FRAMES)
    owner._anim_openings = interpolate_opening(
        from_opening, target_opening, len(owner._anim_frames)
    )
    owner._anim_opening = target_opening
    owner._anim_base_limits = origin_centered_limits(
        limits_for_frames(owner._anim_frames, owner._anim_openings, target)
    )
    owner._anim_limits = zoom_limits(owner._anim_base_limits, owner.zoom_factor)
    if owner.view_limits is None:
        owner.base_view_limits = owner._anim_base_limits
        owner.view_limits = owner._anim_limits
    owner._anim_idx = 0
    owner._anim_target = target
    owner._anim_stop_requested = False
    owner._anim_start = time.perf_counter()
    owner._anim_tick = 1


def step(
    owner: Any,
    *,
    draw_frame: Optional[Callable[[Any, Optional[float], Any, Any], None]] = None,
    on_frame: Optional[Callable[[Any, Optional[float], int], None]] = None,
) -> None:
    """Draw the next interpolated frame and yield to Tk before continuing."""
    if not owner._anim_frames or owner._anim_stop_requested:
        owner._anim_finish()
        return
    frame_count = len(owner._anim_frames)
    elapsed_ms = (time.perf_counter() - owner._anim_start) * 1000.0
    progress = min(1.0, max(0.0, elapsed_ms / ANIMATION_DURATION_MS))
    index = min(int(progress * (frame_count - 1)), frame_count - 1)
    # Preserve the first frame on the initial immediate callback.
    if owner._anim_idx == 0:
        index = 0
    owner._anim_idx = index + 1
    if draw_frame is None:
        owner._draw(
            owner._anim_frames[index], owner._anim_openings[index],
            owner._anim_target, owner._anim_limits,
        )
    else:
        draw_frame(
            owner._anim_frames[index], owner._anim_openings[index],
            owner._anim_target, owner._anim_limits,
        )
    if on_frame is not None:
        try:
            on_frame(owner._anim_frames[index], owner._anim_openings[index], index)
        except Exception:
            pass
    if index >= frame_count - 1:
        owner._anim_finish()
        return

    # Target the configured duration while giving Tk time to paint between updates.
    owner._anim_tick = index + 1
    next_at = owner._anim_start + owner._anim_tick * (
        ANIMATION_DURATION_MS / (frame_count - 1)
    ) / 1000.0
    delay_ms = max(1, int((next_at - time.perf_counter()) * 1000.0))
    if owner._anim_stop_requested:
        return
    try:
        owner._anim_job = owner.root.after(int(delay_ms), owner._anim_step)
    except tk.TclError:
        owner._anim_finish()


def stop(owner: Any) -> None:
    """Request a stop and let the app cancel its timer."""
    owner._anim_stop_requested = True
    owner._cancel_anim_job()
    owner._anim_finish()


def finish(owner: Any, *, canvas_attr: str = "viz_canvas") -> None:
    """Restore controls and adopt the animation's fixed view box."""
    owner._anim_job = None
    canvas = getattr(owner, canvas_attr, None)
    if canvas is not None:
        canvas.draw_idle()
    owner.viz_anim_btn.configure(text="Animate")
    owner.viz_plot_btn.configure(state="normal")
    if getattr(owner, "_anim_base_limits", None) is not None:
        owner.base_view_limits = owner._anim_base_limits
        owner.view_limits = owner._anim_limits


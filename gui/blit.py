"""Fast TkAgg rendering for the moving artists in the 3D arm view."""
from __future__ import annotations

from typing import Any


class ArmCanvasBlitter:
    """Cache the static axes background and repaint only moving arm artists."""

    _DYNAMIC_NAMES = (
        "_link_tubes", "_chain", "_joints", "_finger_paths",
        "_finger_tips", "_finger_tubes", "_wrist_sleeve", "_grip",
        "_target", "_title",
    )

    def __init__(self, root: Any, canvas: Any, view: Any) -> None:
        self.root = root
        self.canvas = canvas
        self.view = view
        self._background = None
        self._key = None
        self._artists: list[Any] = []

    def _dynamic_artists(self) -> list[Any]:
        artists = [
            artist
            for name in self._DYNAMIC_NAMES
            if (artist := getattr(self.view, name, None)) is not None
        ]
        artists.extend(
            item[0] if isinstance(item, tuple) else item
            for item in getattr(self.view, "_joint_hubs", ())
        )
        return artists

    def _current_key(self, artists: list[Any]) -> tuple[Any, ...]:
        ax = self.view.ax
        return (
            tuple(id(artist) for artist in artists),
            tuple(self.canvas.figure.bbox.bounds),
            tuple(ax.get_xlim3d()),
            tuple(ax.get_ylim3d()),
            tuple(ax.get_zlim3d()),
            getattr(ax, "elev", None),
            getattr(ax, "azim", None),
            getattr(ax, "roll", None),
        )

    def _cancel_idle_draw(self) -> None:
        idle_id = getattr(self.canvas, "_idle_draw_id", None)
        if idle_id is None:
            return
        try:
            self.root.after_cancel(idle_id)
        except Exception:
            pass
        try:
            self.canvas._idle_draw_id = None
        except Exception:
            pass

    def _capture(self, artists: list[Any], key: tuple[Any, ...]) -> None:
        from matplotlib.backends.backend_agg import FigureCanvasAgg

        self._cancel_idle_draw()
        for artist in artists:
            artist.set_animated(True)
        self._artists = artists
        FigureCanvasAgg.draw(self.canvas)
        self._background = self.canvas.copy_from_bbox(self.canvas.figure.bbox)
        self._key = key

    def paint(self) -> bool:
        """Blit the current arm pose; return False if the backend cannot blit."""
        if not all(
            hasattr(self.canvas, name)
            for name in ("copy_from_bbox", "restore_region", "blit", "figure")
        ):
            return False
        artists = self._dynamic_artists()
        if not artists:
            return False
        key = self._current_key(artists)
        if self._background is None or key != self._key:
            self._capture(artists, key)
        ax = self.view.ax
        self.canvas.restore_region(self._background)
        draw_queue: list[tuple[float, float, int, Any]] = []
        for order, artist in enumerate(self._artists):
            if not artist.get_visible():
                continue
            if artist is getattr(self.view, "_title", None):
                draw_queue.append((float("inf"), 0.0, order, artist))
                continue
            project = getattr(artist, "do_3d_projection", None)
            if callable(project):
                try:
                    depth = float(project())
                except TypeError:
                    depth = float(project(self.canvas.get_renderer()))
            else:
                depth = 0.0
            draw_queue.append((float(artist.get_zorder()), -depth, order, artist))
        draw_queue.sort(key=lambda item: (item[0], item[1], item[2]))
        for _zorder, _neg_depth, _order, artist in draw_queue:
            ax.draw_artist(artist)
        self.canvas.blit(self.canvas.figure.bbox)
        return True

    def finish(self) -> None:
        """Restore normal artist drawing and schedule one complete repaint."""
        artists = self._artists
        self._artists = []
        self._background = None
        self._key = None
        for artist in artists:
            try:
                artist.set_animated(False)
            except Exception:
                pass
        if artists:
            self.canvas.draw_idle()

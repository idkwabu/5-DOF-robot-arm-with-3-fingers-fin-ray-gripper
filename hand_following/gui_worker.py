"""Background webcam capture for the Dum-E hand-following GUI page.

The worker owns OpenCV/MediaPipe resources and never calls Tk. It keeps only
the newest frame so a slow GUI redraw cannot build an unbounded frame backlog.
"""

from __future__ import annotations

import queue
import threading
from dataclasses import dataclass
from typing import Any, Callable, Optional

from hand_following.camera import CameraBackend
from hand_following.features import HandFeatures


@dataclass(frozen=True)
class CameraUpdate:
    """One preview frame and its selected hand, or a terminal worker error."""

    frame: Any = None
    feature: Optional[HandFeatures] = None
    error: Optional[str] = None


class HandCameraWorker:
    """Capture and detect frames without blocking the Tk event loop."""

    def __init__(
        self,
        args: Any,
        *,
        camera_factory: Callable[[Any], Any] = CameraBackend,
    ) -> None:
        self.args = args
        self.camera_factory = camera_factory
        self.updates: queue.Queue[CameraUpdate] = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        """Start the daemon capture thread once."""
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="dume-hand-camera", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """Ask the capture thread to release its camera and exit."""
        self._stop.set()

    def latest(self) -> Optional[CameraUpdate]:
        """Return the newest frame/error without waiting for the camera."""
        update: Optional[CameraUpdate] = None
        while True:
            try:
                update = self.updates.get_nowait()
            except queue.Empty:
                return update

    def _publish(self, update: CameraUpdate) -> None:
        try:
            self.updates.put_nowait(update)
        except queue.Full:
            try:
                self.updates.get_nowait()
            except queue.Empty:
                pass
            try:
                self.updates.put_nowait(update)
            except queue.Full:
                pass

    def _run(self) -> None:
        camera = None
        try:
            camera = self.camera_factory(self.args)
            camera.open()
            while not self._stop.is_set():
                frame, feature = camera.read_hands()
                if frame is None:
                    raise RuntimeError("Camera stopped while hand following was active.")
                self._publish(CameraUpdate(frame=frame, feature=feature))
        except Exception as error:
            if not self._stop.is_set():
                self._publish(CameraUpdate(error=str(error)))
        finally:
            if camera is not None:
                try:
                    camera.close()
                except Exception:
                    pass\n
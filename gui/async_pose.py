"""Nonblocking latest-pose publisher for the GUI's simulation bridge."""
from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Callable, Mapping


class LatestPosePublisher:
    """Write poses on one worker thread, coalescing stale pending updates."""

    def __init__(self, writer: Callable[[Mapping[str, Any]], Any]) -> None:
        self._writer = writer
        self._condition = threading.Condition()
        self._latest: tuple[int, dict[str, Any]] | None = None
        self._critical: deque[tuple[int, dict[str, Any]]] = deque()
        self._submitted = 0
        self._written = 0
        self._closed = False
        self._trajectory_stop: threading.Event | None = None
        self._trajectory_thread: threading.Thread | None = None
        self._thread = threading.Thread(
            target=self._run, name="dume-pose-bridge", daemon=True
        )
        self._thread.start()

    def submit(self, pose: Mapping[str, Any]) -> int:
        """Queue the newest complete pose without waiting for disk I/O."""
        with self._condition:
            if self._closed:
                return self._submitted
            self._submitted += 1
            sequence = self._submitted
            self._latest = (sequence, dict(pose))
            self._condition.notify()
            return sequence

    def submit_preserving(self, message: Mapping[str, Any]) -> int:
        """Queue a protocol event that must not be replaced by a newer frame."""
        with self._condition:
            if self._closed:
                return self._submitted
            self._submitted += 1
            sequence = self._submitted
            self._critical.append((sequence, dict(message)))
            self._condition.notify()
            return sequence

    def flush(self, timeout: float = 1.0) -> bool:
        """Wait until the newest submitted pose has been written."""
        with self._condition:
            target = self._submitted
            return self._condition.wait_for(
                lambda: self._written >= target or not self._thread.is_alive(),
                timeout=max(0.0, timeout),
            ) and self._written >= target

    def animate(self, poses: tuple[Mapping[str, Any], ...], duration_ms: float) -> None:
        """Submit trajectory samples at their scheduled times off the UI thread."""
        self.stop_trajectory()
        if not poses:
            return
        stop_event = threading.Event()
        self._trajectory_stop = stop_event

        def sample() -> None:
            started = time.perf_counter()
            intervals = max(1, len(poses) - 1)
            for index, pose in enumerate(poses):
                due = started + (duration_ms * index / intervals) / 1000.0
                if stop_event.wait(max(0.0, due - time.perf_counter())):
                    return
                self.submit(pose)

        thread = threading.Thread(
            target=sample, name="dume-pose-sampler", daemon=True
        )
        self._trajectory_thread = thread
        thread.start()

    def stop_trajectory(self, timeout: float = 0.2) -> None:
        event = self._trajectory_stop
        thread = self._trajectory_thread
        self._trajectory_stop = None
        self._trajectory_thread = None
        if event is not None:
            event.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=max(0.0, timeout))

    def close(self, timeout: float = 1.0) -> None:
        """Drain the newest pose and stop the background writer."""
        self.stop_trajectory(timeout)
        self.flush(timeout)
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join(timeout=max(0.0, timeout))

    def _run(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(
                    lambda: self._latest is not None or self._critical or self._closed
                )
                if self._latest is None and not self._critical and self._closed:
                    return
                if self._critical and (
                    self._latest is None
                    or self._critical[0][0] < self._latest[0]
                ):
                    sequence, pose = self._critical.popleft()
                else:
                    sequence, pose = self._latest
                    self._latest = None
            try:
                self._writer(pose)
            except Exception:
                pass
            finally:
                with self._condition:
                    self._written = max(self._written, sequence)
                    self._condition.notify_all()

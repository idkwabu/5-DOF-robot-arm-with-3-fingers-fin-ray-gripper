"""Focused tests for the embedded Hand Following page and camera worker."""

from __future__ import annotations

import base64
import importlib.util
import sys
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from hand_following.controller import HandFollower
from hand_following.features import HandFeatures
from hand_following.gui_worker import CameraUpdate, HandCameraWorker
from hand_following.hand_recognition import build_parser
from hand_following.mapping import DEFAULT_STATE


ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SPEC = importlib.util.spec_from_file_location("dume_hand_page", ROOT / "Dum-E.py")
if SPEC is None or SPEC.loader is None:
    raise RuntimeError("Could not load Dum-E.py")
dume = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = dume
SPEC.loader.exec_module(dume)


class _Variable:
    def __init__(self, value=""):
        self.value = value

    def set(self, value):
        self.value = value


class _Button:
    def __init__(self):
        self.options = {}

    def configure(self, **options):
        self.options.update(options)


class _Root:
    def __init__(self):
        self.jobs = []

    def after(self, delay, callback):
        job = (delay, callback)
        self.jobs.append(job)
        return str(len(self.jobs))

    def after_cancel(self, job):
        return None


def neutral_feature() -> HandFeatures:
    return HandFeatures(0.5, 0.5, 0.3, (0.0, 0.0, -1.0), (0.0, -1.0, 0.0), 0.5)


class CameraWorkerTests(unittest.TestCase):
    def test_open_failure_is_delivered_to_the_gui_thread(self):
        class BrokenCamera:
            def __init__(self, _args):
                pass

            def open(self):
                raise RuntimeError("camera unavailable")

            def close(self):
                pass

        worker = HandCameraWorker(SimpleNamespace(), camera_factory=BrokenCamera)
        worker.start()
        worker._thread.join(1.0)
        update = worker.latest()

        self.assertIsNotNone(update)
        self.assertEqual(update.error, "camera unavailable")

    def test_stop_releases_camera_without_tk_calls(self):
        closed = threading.Event()

        class FakeCamera:
            def __init__(self, _args):
                pass

            def open(self):
                return None

            def read_hands(self):
                time.sleep(0.002)
                return object(), neutral_feature()

            def close(self):
                closed.set()

        worker = HandCameraWorker(SimpleNamespace(), camera_factory=FakeCamera)
        worker.start()
        self.assertTrue(closed.wait(0.01) is False)
        worker.stop()
        worker._thread.join(1.0)

        self.assertTrue(closed.is_set())
        self.assertFalse(worker.running)


class HandFollowingPageTests(unittest.TestCase):
    def make_app(self, feature):
        app = dume.DumEApp.__new__(dume.DumEApp)
        app.root = _Root()
        app.viz_mode = SimpleNamespace(get=lambda: "hand_following")
        app.state = dict(DEFAULT_STATE)
        args = build_parser().parse_args([])
        args.dry_run = True
        args.state = ROOT / "robot_state.json"
        app.hand_follower = HandFollower(
            args, baseline=app.state, monitor_external_state=False
        )
        app.hand_worker = SimpleNamespace(
            latest=Mock(return_value=CameraUpdate(feature=feature, frame=None)),
            stop=Mock(),
        )
        app.hand_job = None
        app.hand_photo = None
        app.hand_calibration_samples = [feature, feature, feature]
        app.hand_calibrating = True
        app.hand_calibration_deadline = time.perf_counter() - 1.0
        app.hand_pose_limiter = dume.PoseRateLimiter(0.0)
        app.hand_last_published = dict(app.state)
        app.hand_status_var = _Variable()
        app.hand_pause_btn = _Button()
        app.hand_preview_label = SimpleNamespace(configure=Mock())
        app._draw = Mock()
        app._refresh_pose_labels = Mock()
        return app

    def test_calibration_and_pose_updates_publish_to_bridge_only(self):
        neutral = neutral_feature()
        moved = replace(neutral, palm_x=0.2)
        app = self.make_app(neutral)

        with patch.object(dume, "publish_simulation_pose") as publish, \
                patch("hand_following.controller.write_state_files") as write_files:
            dume.DumEApp._hand_tick(app)
            self.assertIsNotNone(app.hand_follower.calibration.neutral)
            self.assertFalse(app.hand_calibrating)
            app.hand_worker.latest.return_value = CameraUpdate(feature=moved)
            dume.DumEApp._hand_tick(app)

        publish.assert_called_once()
        pose, = publish.call_args.args
        self.assertEqual(publish.call_args.kwargs["source"], "hand_following")
        self.assertNotEqual(pose["base"], DEFAULT_STATE["base"])
        self.assertTrue(write_files.call_count == 0)
        app._draw.assert_called()
        app._refresh_pose_labels.assert_called()

    def test_preview_is_encoded_as_a_tk_supported_png(self):
        import cv2
        import numpy as np

        app = dume.DumEApp.__new__(dume.DumEApp)
        app.hand_preview_label = SimpleNamespace(configure=Mock())
        frame = np.zeros((8, 10, 3), dtype=np.uint8)
        photo = object()

        with patch.object(dume.tk, "PhotoImage", return_value=photo) as image:
            dume.DumEApp._show_hand_preview(app, frame)

        png_data = base64.b64decode(image.call_args.kwargs["data"])
        self.assertTrue(png_data.startswith(b"\x89PNG\r\n\x1a\n"))
        self.assertIs(app.hand_photo, photo)
        app.hand_preview_label.configure.assert_called_once_with(image=photo, text="")

    def test_pause_resume_and_stop_release_capture(self):
        feature = neutral_feature()
        app = self.make_app(feature)
        app.hand_follower.finish_calibration([feature], baseline=app.state)
        app.hand_calibrating = False

        dume.DumEApp._toggle_hand_pause(app)
        self.assertTrue(app.hand_follower.paused)
        self.assertEqual(app.hand_pause_btn.options["text"], "Resume")
        dume.DumEApp._toggle_hand_pause(app)
        self.assertFalse(app.hand_follower.paused)
        self.assertEqual(app.hand_pause_btn.options["text"], "Pause")
        self.assertFalse(app.hand_calibrating)
        dume.DumEApp._hand_tick(app)
        self.assertTrue(app.hand_follower.active)

        worker = app.hand_worker
        dume.DumEApp._stop_hand_following(app, "stopped")
        worker.stop.assert_called_once()
        self.assertIsNone(app.hand_worker)
        self.assertEqual(app.hand_status_var.value, "stopped")

    def test_mode_exit_stops_hand_following(self):
        app = dume.DumEApp.__new__(dume.DumEApp)
        app._active_mode = "hand_following"
        app.viz_mode = SimpleNamespace(get=lambda: "command")
        app._stop_hand_following = Mock()
        app.cmd_frame = SimpleNamespace(pack=lambda **_kwargs: None, pack_forget=lambda: None)
        app.cmd_buttons = SimpleNamespace(pack=lambda **_kwargs: None, pack_forget=lambda: None)
        app.viz_panes = object()

        dume.DumEApp._toggle_mode(app)

        app._stop_hand_following.assert_called_once_with("Hand following stopped.")


if __name__ == "__main__":
    unittest.main()

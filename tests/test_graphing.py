from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from core.simulation_bridge import publish_message, publish_pose, subscribe
from graphing.recorder import (
    TrajectoryRecorder,
    export_bundle,
    load_samples_csv,
)


def bridge_pose(base: float = 0.0) -> dict[str, float]:
    return {
        "base": base,
        "joint1": 90.0,
        "joint2": 0.0,
        "joint3": 0.0,
        "gripper_roll": 0.0,
        "gripper": 0.0,
    }


class SimulationBridgeObserverTests(unittest.TestCase):
    def test_observers_receive_successful_messages_and_can_unsubscribe(self) -> None:
        received = []
        unsubscribe = subscribe(received.append)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "simulation_bridge.json"
            published = publish_pose(bridge_pose(12.0), path=path)
            saved = json.loads(path.read_text(encoding="utf-8"))
            unsubscribe()
            publish_pose(bridge_pose(24.0), path=path)

        self.assertEqual(received, [published])
        self.assertEqual(saved["pose_deg"]["base"], 12.0)

    def test_observer_failure_does_not_interrupt_publish(self) -> None:
        received = []

        def fail(_payload):
            raise RuntimeError("observer failure")

        unsubscribe_fail = subscribe(fail)
        unsubscribe_capture = subscribe(received.append)
        try:
            with tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / "simulation_bridge.json"
                published = publish_pose(bridge_pose(), path=path)
                self.assertTrue(path.exists())
        finally:
            unsubscribe_fail()
            unsubscribe_capture()

        self.assertEqual(received, [published])


class TrajectoryRecordingTests(unittest.TestCase):
    def test_records_pose_frame_and_waypoint_events(self) -> None:
        recorder = TrajectoryRecorder()
        recorder.start()
        unsubscribe = subscribe(recorder.record_message)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "simulation_bridge.json"
            publish_message({
                "protocol_version": 1,
                "event_type": "pose",
                "timestamp_unix": 10.0,
                "source": "gui",
                "pose_deg": bridge_pose(10.0),
            }, path=path)
            for event_id, (event_type, timestamp, base) in enumerate((
                ("frame", 10.5, 20.0),
                ("waypoint", 11.0, 30.0),
            ), start=1):
                publish_message({
                    "protocol_version": 1,
                    "event_type": event_type,
                    "timestamp_unix": timestamp,
                    "source": "pick_place",
                    "sequence_id": "test_sequence",
                    "event_id": event_id,
                    "waypoint": {
                        "name": "Hover-pick",
                        "ball_phase": "hover",
                    },
                    "scene": {"ball": {}},
                    "pose_deg": bridge_pose(base),
                }, path=path)
        unsubscribe()

        samples = recorder.stop()
        self.assertEqual([sample.event_type for sample in samples], [
            "pose", "frame", "waypoint",
        ])
        self.assertEqual(samples[-1].waypoint, "Hover-pick")
        self.assertEqual(samples[-1].time_s, 1.0)

    def test_start_clears_and_bundle_round_trips_frame_csv(self) -> None:
        recorder = TrajectoryRecorder()
        recorder.start()
        recorder.record_message({
            "event_type": "pose",
            "timestamp_unix": 10.0,
            "source": "gui",
            "pose_deg": bridge_pose(10.0),
        })
        recorder.start(clear=True)
        recorder.record_message({
            "event_type": "pose",
            "timestamp_unix": 20.0,
            "source": "gui",
            "pose_deg": bridge_pose(20.0),
        })
        samples = recorder.stop()

        with tempfile.TemporaryDirectory() as directory:
            bundle = export_bundle(samples, Path(directory) / "session_test")
            reloaded = load_samples_csv(bundle["frames_csv"])
            self.assertTrue(bundle["waypoints_csv"].exists())
            self.assertTrue(bundle["plot_png"].exists())

        self.assertEqual(len(reloaded), 1)
        self.assertEqual(reloaded[0].base, 20.0)

    def test_gui_record_toggle_starts_fresh_and_exports_on_stop(self) -> None:
        import importlib.util
        import sys

        root = Path(__file__).resolve().parents[1]
        spec = importlib.util.spec_from_file_location("dume_graphing_test", root / "Dum-E.py")
        self.assertIsNotNone(spec)
        self.assertIsNotNone(spec.loader)
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)

        app = object.__new__(module.DumEApp)
        app.trajectory_recorder = TrajectoryRecorder()
        app.record_btn = Mock()
        app.cmd_status = Mock()
        app._log = Mock()
        with patch("graphing.recorder.export_bundle", return_value={"dir": Path("session_test")}) as export:
            app._toggle_recording()
            self.assertTrue(app.trajectory_recorder.recording)
            app.trajectory_recorder.record_message({
                "event_type": "pose",
                "timestamp_unix": 10.0,
                "source": "gui",
                "pose_deg": bridge_pose(),
            })
            app._toggle_recording()

        self.assertFalse(app.trajectory_recorder.recording)
        export.assert_called_once()
        self.assertEqual(app.record_btn.configure.call_args_list[0].kwargs["text"], "Stop")
        self.assertEqual(app.record_btn.configure.call_args_list[1].kwargs["text"], "Record")


if __name__ == "__main__":
    unittest.main()

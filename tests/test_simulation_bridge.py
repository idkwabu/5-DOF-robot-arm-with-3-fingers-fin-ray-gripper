from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from core.simulation_bridge import publish_stop


class SimulationBridgeStopTests(unittest.TestCase):
    def test_stop_publishes_a_valid_terminal_hold_event(self) -> None:
        pose = {
            "base": 0.0,
            "joint1": 90.0,
            "joint2": 0.0,
            "joint3": 0.0,
            "gripper_roll": 0.0,
            "gripper": 0.0,
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "simulation_bridge.json"
            message = publish_stop(pose, source="test_stop", path=path)
            saved = json.loads(path.read_text(encoding="utf-8"))

        self.assertEqual(message["event_type"], "stop")
        self.assertEqual(saved["source"], "test_stop")
        self.assertEqual(saved["pose_deg"], pose)
        self.assertIsInstance(saved["timestamp_unix"], (int, float))


if __name__ == "__main__":
    unittest.main()

"""Offline smoke tests for the MIMO-LADRC actual-current watchdog.

Run:
    python3 -m unittest discover -s tests -v

Tests do not open a real CAN interface or start ROS 2.
"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

MODULE_PATH = Path(__file__).resolve().parents[1] / "can_launch_watchdog.py"
spec = importlib.util.spec_from_file_location("can_launch_watchdog", MODULE_PATH)
watchdog = importlib.util.module_from_spec(spec)
spec.loader.exec_module(watchdog)


class FakeCanSocket:
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


class AlreadyExitedProcess:
    def poll(self):
        return 0


class ActualCurrentWatchdogTests(unittest.TestCase):
    def test_required_can_ids_and_dlc(self):
        minimum = watchdog.feedback_frame_lengths(1)
        self.assertEqual(minimum, {0x181: 8, 0x281: 4, 0x381: 8})
        self.assertTrue(watchdog.valid_feedback_frame(0x181, 8, minimum))
        self.assertTrue(watchdog.valid_feedback_frame(0x281, 4, minimum))
        self.assertTrue(watchdog.valid_feedback_frame(0x381, 8, minimum))
        self.assertFalse(watchdog.valid_feedback_frame(0x281, 3, minimum))
        self.assertFalse(watchdog.valid_feedback_frame(0x181, 4, minimum))
        self.assertFalse(watchdog.valid_feedback_frame(0x381, 4, minimum))
        self.assertFalse(watchdog.valid_feedback_frame(0x282, 8, minimum))
        self.assertEqual(
            watchdog.feedback_frame_lengths(3), {0x183: 8, 0x283: 4, 0x383: 8})

    def test_supervisor_forwards_exact_mode_to_launch(self):
        sock = FakeCanSocket()
        launch_calls = []
        can_ids = []

        def fake_can_socket(interface, ids):
            self.assertEqual(interface, "can0")
            can_ids.extend(ids)
            return sock

        def fake_popen(command, **kwargs):
            launch_calls.append((command, kwargs))
            return AlreadyExitedProcess()

        args = SimpleNamespace(
            can_interface="can0", node_id=1,
            package="zlac_can_bringup",
            launch_file="zlac_can_bringup.launch.py",
            log_file=watchdog.DEFAULT_LOG_FILE,
            startup_timeout=15.0, feedback_timeout=2.0,
            log_timeout=5.0, status_interval=10.0)
        with (
            patch.object(watchdog, "open_can_socket", side_effect=fake_can_socket),
            patch.object(watchdog.subprocess, "Popen", side_effect=fake_popen),
            patch.object(watchdog, "log"),
            patch.object(watchdog, "STOP_REQUESTED", False)
        ):
            result = watchdog.monitor_one_launch(args)

        self.assertIn("exit=0", result)
        self.assertEqual(can_ids, [0x181, 0x281, 0x381])
        self.assertTrue(sock.closed)
        self.assertEqual(len(launch_calls), 1)
        command, kwargs = launch_calls[0]
        self.assertEqual(
            command,
            ["ros2", "launch", "zlac_can_bringup", "zlac_can_bringup.launch.py"])
        self.assertTrue(kwargs["start_new_session"])
        self.assertEqual(
            kwargs["env"]["ZLAC_CONTROL_MODE"],
            "mimo_ladrc_no_breakaway_actual_current")

    def test_all_three_streams_are_required(self):
        last_seen = {0x181: 10.0, 0x281: None, 0x381: 10.0}
        self.assertIsNone(watchdog.failure_reason(last_seen, 0.0, 10.0, 15, 2))
        reason = watchdog.failure_reason(last_seen, 0.0, 16.0, 15, 2)
        self.assertIn("0x281", reason)

    def test_current_staleness_requests_restart(self):
        last_seen = {0x181: 20.0, 0x281: 17.0, 0x381: 20.0}
        reason = watchdog.failure_reason(last_seen, 0.0, 20.0, 15, 2)
        self.assertIn("0x281", reason)
        self.assertNotIn("0x181", reason)
        self.assertNotIn("0x381", reason)

    def test_default_log_is_actual_current_mode(self):
        self.assertEqual(
            watchdog.DEFAULT_LOG_FILE,
            "/tmp/mimo_ladrc_no_breakaway_actual_current_200hz.csv")
        self.assertEqual(
            watchdog.CONTROL_MODE, "mimo_ladrc_no_breakaway_actual_current")


if __name__ == "__main__":
    unittest.main()

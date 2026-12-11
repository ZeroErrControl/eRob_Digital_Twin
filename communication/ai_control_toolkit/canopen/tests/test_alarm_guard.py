"""Offline alarm injection tests. Never opens a physical adapter."""
import contextlib
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_canopen as co
import motion_jobs as jobs
import parameter_snapshot as ps
from test_motion_jobs import Bench, WAIT, STOP, run_job

class AlarmBoundaryTests(unittest.TestCase):
    def fake(self, **changes):
        session = co.Session.__new__(co.Session)
        session.network = SimpleNamespace(check=Mock())
        session.node = SimpleNamespace(id=10)  # pp_setpoint/disable cancel the focused node's pending PP first
        values = dict(Statusword=0x27, ErrorCode=0, ErrorRegister=0)
        values.update(changes)
        session.read = Mock(side_effect=lambda ref: values[ref])
        session.write = Mock()
        session.focus = lambda _: contextlib.nullcontext()
        session.phase = lambda _: contextlib.nullcontext()
        return session

    def test_each_independent_alarm_blocks_preparation_without_writes(self):
        for change in [dict(Statusword=0x2f), dict(ErrorCode=0x7314), dict(ErrorRegister=0x11)]:
            with self.subTest(change=change):
                session = self.fake(**change)
                with self.assertRaises(co.DriveAlarmError):
                    session.motion_readiness_check()
                session.write.assert_not_called()

    def test_clear_all_three_fields_passes(self):
        values = self.fake().fault_check()
        self.assertEqual(values, dict(Statusword=0x27, ErrorCode=0, ErrorRegister=0))

    def test_unreadable_alarm_field_never_defaults_to_zero(self):
        for failed in ["Statusword", "ErrorCode", "ErrorRegister"]:
            session = self.fake()
            old = session.read.side_effect
            def read(ref):
                if ref == failed: raise TimeoutError("injected read failure")
                return old(ref)
            session.read.side_effect = read
            with self.subTest(field=failed), self.assertRaises(TimeoutError):
                session.motion_readiness_check()
            session.write.assert_not_called()

    def test_axis_runtime_catches_register_without_status_fault_bit(self):
        session = self.fake(ErrorRegister=0x11)
        with self.assertRaises(jobs.JobFailure) as caught:
            jobs.axis_health(session, 10)
        self.assertEqual(caught.exception.can_id, 10)
        self.assertEqual(caught.exception.kind, "fault")
        self.assertEqual(caught.exception.details["ErrorRegister"], 17)

    def test_wait_success_cannot_bypass_alarm(self):
        session = self.fake(ErrorCode=0x8120)
        with self.assertRaises(co.DriveAlarmError):
            session.wait_for(lambda: True, "already reached")
        session.write.assert_not_called()

    def test_pp_setpoint_rechecks_before_clearing_halt(self):
        session = self.fake(ErrorRegister=17)
        with self.assertRaises(co.DriveAlarmError):
            session.pp_setpoint(123)
        session.write.assert_not_called()

    def test_disabled_confirmation_still_works_with_alarm(self):
        session = self.fake(Statusword=0x40, ErrorRegister=17)
        session.disable()
        session.write.assert_called_once_with("Controlword", 0, False)

    def test_snapshot_marks_register_missing_or_nonzero_blocked(self):
        base = [{"index":"0x6041","subindex":0,"status":"read","value":0x40},
                {"index":"0x603F","subindex":0,"status":"read","value":0}]
        self.assertEqual(ps.readiness(base)["assessment"], "blocked")
        rows = base + [{"index":"0x1001","subindex":0,"status":"read","value":17}]
        self.assertEqual(ps.readiness(rows)["assessment"], "blocked")
        self.assertEqual(ps.readiness(rows)["error_register"], 17)

class AlarmJobTests(unittest.TestCase):
    def setUp(self):
        self.rig = Bench()
        self.drive = self.rig.add(3, position=1000, mode=1)
        self.rig.start()
        self.session = self.rig.session(3)

    def tearDown(self):
        self.rig.close()

    def test_register_alarm_before_start_sends_no_commands(self):
        self.drive.store("ErrorRegister", 17)
        with self.assertRaises(co.DriveAlarmError):
            run_job(self.session, "--can-id", 3, "move-wait", "--target", 100, *WAIT,
                    *STOP, "--after", "stop")
        self.assertEqual(self.drive.writes, [])

    def test_code_only_alarm_during_move_halts_and_skips_return(self):
        old = self.session.read
        def read(ref):
            if ref == "ErrorCode" and self.drive.setpoints:
                return 0x8120
            return old(ref)
        with patch.object(self.session, "read", side_effect=read):
            result = run_job(self.session, "--can-id", 3, "sequence",
                             "--point", "5000:q0", "--point", "q0", *WAIT,
                             *STOP, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(self.drive.setpoints, 1)
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])
        self.assertIn("8120", result["error"])

    def test_register_only_alarm_during_move_halts_and_skips_return(self):
        self.drive.on_setpoint = lambda _: self.drive.store("ErrorRegister", 17)
        result = run_job(self.session, "--can-id", 3, "sequence",
                         "--point", "5000:q0", "--point", "q0", *WAIT,
                         *STOP, "--after", "stop")
        self.assertFalse(result["ok"])
        self.assertEqual(self.drive.setpoints, 1)
        self.assertTrue(result["stop"]["halt_sent"])
        self.assertTrue(result["stop"]["stopped"])

    def test_readonly_monitor_remains_available_with_alarm(self):
        self.drive.store("ErrorRegister", 17)
        result = jobs.monitor(self.session, [3], ["ErrorRegister"], .05, 10)
        self.assertTrue(result["ok"])
        self.assertEqual(result["start_snapshot"][0]["values"]["ErrorRegister"], 17)
        self.assertEqual(self.drive.writes, [])

if __name__ == "__main__":
    unittest.main()


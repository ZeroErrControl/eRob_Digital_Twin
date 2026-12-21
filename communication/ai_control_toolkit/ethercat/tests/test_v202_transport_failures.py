"""Transport failures around an already-authorized motion request. Pure mocks; no I/O."""
import contextlib
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr_ethercat as cli
import ethercat_runtime as rt

ARGS = ["--interface", "virtual:2", "--port", "1", "--slave", "1", "move-wait",
        "--target", "5", "--speed", "1000", "--position-window", "20",
        "--stable-seconds", "0", "--timeout", "1", "--after", "stop", "--stop-speed-window", "10"]
FIELDS = dict(slave=1, target=5, speed=1000, position_window=20,
              stable_seconds=0, timeout=1, stop_speed_window=10)

class ClientFailureTests(unittest.TestCase):
    def test_lost_start_reply_attempts_stop_and_keeps_original_error(self):
        calls = []
        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "move-wait":
                raise RuntimeError("accepted then reply lost")
            return dict(ok=True, halt_sent=True, stopped=True, slave=payload["slave"])
        with patch.object(rt, "request", side_effect=request):
            result = rt.Client(1, "virtual:2").run_job("move-wait", after="stop", **FIELDS)
        self.assertEqual([x["action"] for x in calls], ["move-wait", "stop"])
        self.assertFalse(result["ok"])
        self.assertTrue(result["halt_sent"])
        self.assertTrue(result["stopped"])
        self.assertIn("accepted then reply lost", result["error"])
        self.assertTrue(result["simulated"])

    def test_multi_start_loss_stops_all_named_axes_despite_second_interrupt(self):
        calls = []
        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "multi-move":
                raise RuntimeError("start reply lost")
            if payload["slave"] == 1:
                raise KeyboardInterrupt()
            return dict(ok=True, halt_sent=True, stopped=True, slave=2)
        with patch.object(rt, "request", side_effect=request), self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).run_job("multi-move", after="stop",
                lanes=[dict(slave=1), dict(slave=2)], speed=1000, stop_speed_window=10, position_window=20)
        result = caught.exception.result
        self.assertEqual([p.get("slave") for p in calls[1:]], [1, 2])
        self.assertIsNone(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        self.assertIsNone(result["cancelled"])
        self.assertIn("start reply lost", result["error"])
        self.assertTrue(result["interrupted"])

    def test_interrupt_during_cancel_is_reraised_without_duplicate_cancel(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "move-wait":
                return dict(ok=True, job_id="j1", max_duration_s=1)
            if payload["action"] == "job-result":
                raise RuntimeError("poll failure")
            raise KeyboardInterrupt()
        with patch.object(rt, "request", side_effect=request), self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).run_job("move-wait", after="stop", **FIELDS)
        self.assertEqual(calls, ["move-wait", "job-result", "job-cancel"])
        self.assertIsNone(caught.exception.result["halt_sent"])
        self.assertIn("poll failure", caught.exception.result["error"])

    def test_interrupt_after_halt_ack_preserves_acknowledgement(self):
        def request(port, payload):
            if payload["action"] == "job-cancel":
                return dict(ok=True, pending=True, job_id="j1", cancelled=True, halt_sent=True, stopped=None)
            raise KeyboardInterrupt()
        with patch.object(rt, "request", side_effect=request), self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).cancel("j1", "poll failure")
        self.assertTrue(caught.exception.result["halt_sent"])
        self.assertIsNone(caught.exception.result["stopped"])

    def test_interrupt_during_pending_sleep_does_not_cancel_twice(self):
        calls = []
        def request(port, payload):
            action = payload["action"]
            calls.append(action)
            if action == "move-wait":
                return dict(ok=True, job_id="j1", max_duration_s=1)
            if action == "job-cancel":
                return dict(ok=False, pending=True, job_id="j1", cancelled=True, halt_sent=True, stopped=None)
            if "job-cancel" not in calls:
                raise RuntimeError("poll failure")
            return dict(ok=True, pending=True, job_id="j1")
        with patch.object(rt, "request", side_effect=request), \
                patch.object(rt.time, "sleep", side_effect=KeyboardInterrupt()), \
                self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).run_job("move-wait", after="stop", **FIELDS)
        self.assertEqual(calls, ["move-wait", "job-result", "job-cancel", "job-result"])
        self.assertTrue(caught.exception.result["halt_sent"])
        self.assertIsNone(caught.exception.result["stopped"])

    def test_stop_ack_is_not_a_cancellation_ack(self):
        for cancelled in (None, False):
            with self.subTest(cancelled=cancelled):
                reply = dict(ok=True, halt_sent=True, stopped=True)
                if cancelled is False:
                    reply["cancelled"] = False
                with patch.object(rt, "request", return_value=reply):
                    result = rt.Client(1).cancel("j1", "poll failure")
                self.assertIs(result["cancelled"], cancelled)
                self.assertTrue(result["halt_sent"])
                self.assertTrue(result["stopped"])
                self.assertNotIn("cancelled", result["error"])

    def test_initial_ctrl_c_is_preserved_after_interrupted_stop(self):
        calls = []
        def request(port, payload):
            calls.append(payload)
            if payload["action"] == "multi-move" or payload.get("slave") == 1:
                raise KeyboardInterrupt()
            return dict(ok=True, halt_sent=True, stopped=True, slave=2)
        with patch.object(rt, "request", side_effect=request), self.assertRaises(rt.Interrupted) as caught:
            rt.Client(1).run_job("multi-move", after="stop", lanes=[dict(slave=1), dict(slave=2)],
                                speed=1000, stop_speed_window=10, position_window=20)
        self.assertEqual([p.get("slave") for p in calls[1:]], [1, 2])
        self.assertIsNone(caught.exception.result["halt_sent"])

    def test_explicit_service_rejection_does_not_send_stop(self):
        with patch.object(rt, "request", return_value=dict(ok=False, error="invalid target")) as request:
            result = rt.Client(1).run_job("move-wait", after="stop", **FIELDS)
        self.assertEqual(request.call_count, 1)
        self.assertEqual(result["error"], "invalid target")

    def test_unserializable_payload_is_rejected_without_any_network_request(self):
        with patch.object(rt.urllib.request, "urlopen", side_effect=AssertionError("network forbidden")) as open_url:
            result = rt.Client(1).run_job("move-wait", after="stop", extra=object(), **FIELDS)
        open_url.assert_not_called()
        self.assertFalse(result["ok"])
        self.assertTrue(result["invalid_request"])
        self.assertNotIn("transport_error", result)

    def test_observe_start_failure_never_sends_stop(self):
        with patch.object(rt, "request", side_effect=RuntimeError("read failed")) as request:
            result = rt.Client(1).run_job("observe", after=None, slaves=[1], seconds=1)
        self.assertFalse(result["ok"])
        self.assertEqual(request.call_count, 1)

    def test_generic_read_only_request_failure_never_sends_stop(self):
        with patch.object(rt, "request", side_effect=RuntimeError("read failed")) as request:
            result = rt.Client(1).run_job("status", after="preserve", slave=1)
        self.assertFalse(result["ok"])
        self.assertEqual(request.call_count, 1)

    def test_valid_preserve_ack_without_job_id_remains_successful(self):
        with patch.object(rt, "request", return_value=dict(ok=True, slave=1)) as request:
            result = rt.Client(1).motion(1, "velocity", after="preserve", speed=1000)
        self.assertTrue(result["ok"])
        self.assertEqual(request.call_count, 1)

class CliFailureTests(unittest.TestCase):
    def invoke(self, fake, args=ARGS):
        with patch.object(rt, "request", side_effect=fake), contextlib.redirect_stdout(io.StringIO()) as out:
            code = cli.main(args)
        return code, json.loads(out.getvalue())

    def test_poll_failure_cancels_and_preserves_original_failure(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "move-wait":
                return dict(ok=True, job_id="j1", max_duration_s=1)
            if payload["action"] == "job-result":
                raise RuntimeError("poll reply lost")
            return dict(ok=False, job_id="j1", cancelled=True, halt_sent=True, stopped=True)
        code, result = self.invoke(request)
        self.assertEqual(calls, ["move-wait", "job-result", "job-cancel"])
        self.assertEqual(code, 1)
        self.assertIn("poll reply lost", result["error"])
        self.assertTrue(result["stopped"])

    def test_start_reply_loss_attempts_stop(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "move-wait":
                raise RuntimeError("start reply lost")
            return dict(ok=True, slave=1, halt_sent=True, stopped=True)
        code, result = self.invoke(request)
        self.assertEqual(calls, ["move-wait", "stop"])
        self.assertEqual(code, 1)
        self.assertTrue(result["stopped"])
        self.assertIn("start reply lost", result["error"])

    def test_lost_start_and_stop_replies_report_unknown(self):
        def request(port, payload):
            raise RuntimeError("no reply")
        code, result = self.invoke(request)
        self.assertEqual(code, 1)
        self.assertIsNone(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        self.assertIsNone(result["cancelled"])

    def test_cancel_reply_loss_is_not_claimed_cancelled(self):
        with patch.object(rt, "request", side_effect=RuntimeError("cancel reply lost")):
            result = cli.cancel_job(1, "j1", "poll failure")
        self.assertIsNone(result["cancelled"])
        self.assertIsNone(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        self.assertIsNone(result["cancel_delivered"])
        self.assertNotIn("cancelled", result["error"])
        self.assertNotIn("not delivered", result["error"])

    def test_pending_cancel_sleep_interrupt_returns_json_result(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            if payload["action"] == "job-cancel":
                return dict(ok=False, pending=True, job_id="j1", cancelled=True, halt_sent=True, stopped=None)
            return dict(ok=True, pending=True, job_id="j1")
        with patch.object(rt, "request", side_effect=request), \
                patch.object(rt.time, "sleep", side_effect=KeyboardInterrupt()):
            result = cli.cancel_job(1, "j1", "poll failure")
        self.assertEqual(calls, ["job-cancel", "job-result"])
        self.assertTrue(result["interrupted"])
        self.assertTrue(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        json.dumps(result)

    def test_pending_cancel_poll_failure_keeps_confirmed_halt(self):
        def request(port, payload):
            if payload["action"] == "job-cancel":
                return dict(ok=True, pending=True, job_id="j1", cancelled=True, halt_sent=True, stopped=None)
            raise RuntimeError("final result lost")
        with patch.object(rt, "request", side_effect=request):
            result = cli.cancel_job(1, "j1", "poll failure")
        self.assertFalse(result["ok"])
        self.assertTrue(result["halt_sent"])
        self.assertIsNone(result["stopped"])
        self.assertTrue(result["pending"])

    def test_read_only_status_failure_sends_no_stop(self):
        calls = []
        def request(port, payload):
            calls.append(payload["action"])
            raise RuntimeError("status read failed")
        code, result = self.invoke(request, ["--interface", "virtual:2", "--port", "1", "status"])
        self.assertEqual(calls, ["status"])
        self.assertEqual(code, 1)
        self.assertFalse(result["ok"])

if __name__ == "__main__":
    unittest.main()


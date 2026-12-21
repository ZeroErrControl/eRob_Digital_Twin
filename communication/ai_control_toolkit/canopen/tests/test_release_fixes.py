"""Offline regressions for V2.0 release closeout fixes (CANopen): in-memory CAN bus plus
the simulated drive defined locally, never touching any physical adapter.
All simulated drive values are synthetic and do not represent physical joints."""
import contextlib
import io
import json
import logging
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import zeroerr_canopen as co
import motion_jobs as jobs
from test_motion_jobs import Bench, parse

# Offline tests provoke SDO timeouts / aborts on purpose; the results carry them. The library also logs each one
# ("Transfer aborted by client ...") to stderr, which reads like a failure: keep that logger quiet in the tests.
logging.getLogger("canopen.sdo.client").setLevel(logging.CRITICAL)


def run_job(session, *argv):
    args = parse(*argv)
    jobs.validate(args)
    return jobs.run(session, args)


class ArrivalNeedsSpeedTests(unittest.TestCase):
    """Unified standstill rule across protocols: every sample during arrival hold must satisfy |SpdActual| <= --stop-speed-tolerance."""

    CRITERIA = {"position_window_count": 50, "stable_tolerance_count": 400, "stable_seconds": .1,
                "speed_tolerance_count_s": 291}

    def test_fast_samples_never_arrive(self):
        arrival = jobs.Arrival(100, self.CRITERIA)
        for i in range(20):
            self.assertFalse(arrival.update(i * .02, 100, 3000))  # spread 0 but still fast

    def test_slow_samples_arrive_after_the_hold(self):
        arrival = jobs.Arrival(100, self.CRITERIA)
        self.assertFalse(arrival.update(0.00, 100, 3000))
        self.assertFalse(arrival.update(0.05, 100, 0))
        self.assertFalse(arrival.update(0.12, 100, 0))  # the fast sample is still inside the last 0.1 s
        self.assertTrue(arrival.update(0.16, 100, 0))
        self.assertEqual(arrival.max_speed, 0)

    def test_missing_speed_is_not_slow(self):
        arrival = jobs.Arrival(100, self.CRITERIA)
        self.assertFalse(arrival.update(0.0, 100, None))
        self.assertFalse(arrival.update(0.2, 100, None))

    def test_criteria_name_the_speed_rule(self):
        args = parse("--can-id", 1, "move-wait", "--target", 1, "--speed", 10, "--position-window", 5,
                     "--stable-seconds", .1, "--wait-timeout", 1, "--after", "stop", "--stop-speed-tolerance", 291)
        criteria = jobs.wait_criteria(args)
        self.assertEqual(criteria["speed_tolerance_count_s"], 291)
        self.assertIn("--stop-speed-tolerance", criteria["rule"])


class PreserveSettledTests(unittest.TestCase):
    """CANopen position jobs with --after preserve must not declare arrival while still moving inside a wide window (matching EtherCAT)."""

    def setUp(self):
        self.bench = Bench()
        self.drive = self.bench.add(3)
        self.bench.start()
        self.session = self.bench.session(3)
        self.addCleanup(self.bench.close)

    def test_wide_window_waits_for_the_axis_to_settle(self):
        result = run_job(self.session, "--can-id", 3, "move-wait", "--target", 1500, "--relative",
                         "--speed", 3000, "--position-window", 30000, "--stable-window", 400,
                         "--stable-seconds", .1, "--wait-timeout", 5, "--poll-ms", 2,
                         "--after", "preserve", "--stop-speed-tolerance", 291)
        self.assertTrue(result["ok"], result.get("error"))
        final = result["final_state"][0]
        self.assertLessEqual(abs(final["SpdActual"]), 291, final)
        self.assertEqual(final["Pos"], 1500)
        self.assertLessEqual(result["segments"][0]["max_abs_speed_in_hold"], 291)


INVALID_THRESHOLD = ("Speed tolerance is not below motion speed, making standstill detection invalid; "
                     "specify a threshold significantly smaller than motion speed")


class SpeedThresholdBelowMotionSpeedTests(unittest.TestCase):
    """release_wf_last-1 (important): when --stop-speed-tolerance (shared by standstill confirmation and arrival hold)
    is >= motion speed, the criterion is invalid and rejected before opening the adapter or sending any command;
    the default 10 count/s is checked as well."""

    WAIT_ARGS = ["--position-window", 30000, "--stable-window", 400, "--stable-seconds", .1, "--wait-timeout", 5]

    def refused(self, *argv):
        args = parse(*argv)
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            jobs.validate(args)

    def test_validate_refuses_every_position_job_and_velocity_run(self):
        cases = {
            "move-wait": ("--can-id", 3, "move-wait", "--target", 1500, "--relative", "--speed", 3000),
            "sequence": ("--can-id", 3, "sequence", "--point", "q0+3000", "--point", "q0", "--speed", 3000),
            "axis-move": ("--can-ids", "1,2", "axis-move", "--axis", 1, "--point", "q0+3000",
                          "--other-tolerance", 10, "--speed", 3000),
            "queue": ("--can-ids", "1,2", "queue", "--point", "q0+3000", "--speed", 3000),
            "multi-move": ("--can-ids", "1,2", "multi-move", "--point", "q0+3000", "--speed", 3000),
        }
        for name, argv in cases.items():
            for tolerance in (3000, 5000):
                with self.subTest(job=name, tolerance=tolerance):
                    self.refused(*argv, *self.WAIT_ARGS, "--after", "preserve", "--stop-speed-tolerance", tolerance)
        for speed in (3000, -3000):
            with self.subTest(job="velocity-run", speed=speed):
                self.refused("--can-id", 3, "velocity-run", f"--speed={speed}", "--run-seconds", 1,
                             "--rest-seconds", 0, "--position-guard", 100000, "--after", "stop",
                             "--stop-speed-tolerance", 3000)

    def test_default_tolerance_counts_too(self):
        self.refused("--can-id", 3, "move-wait", "--target", 100, "--speed", 10, *self.WAIT_ARGS, "--after", "stop")
        args = parse("--can-id", 3, "move-wait", "--target", 100, "--speed", 11, *self.WAIT_ARGS, "--after", "stop")
        jobs.validate(args)  # 11 > default 10: accepted

    def test_threshold_below_the_speed_is_accepted(self):
        args = parse("--can-id", 3, "move-wait", "--target", 1500, "--relative", "--speed", 3000, *self.WAIT_ARGS,
                     "--after", "preserve", "--stop-speed-tolerance", 291)
        jobs.validate(args)

    def main(self, *argv):
        with patch.object(co, "Session", side_effect=AssertionError("Must not open adapter")) as session, \
                contextlib.redirect_stdout(io.StringIO()) as out:
            code = co.main(["--interface", "virtual", "--channel", "3", *map(str, argv)])
        return code, json.loads(out.getvalue()), session

    def test_cli_refuses_before_opening_the_adapter(self):
        for argv in (("--can-id", 3, "move-wait", "--target", 1500, "--relative", "--speed", 3000, *self.WAIT_ARGS,
                      "--after", "preserve", "--stop-speed-tolerance", 5000),
                     ("--can-id", 3, "motion", "velocity", "--speed=-3000", "--seconds", 1, "--after", "stop",
                      "--stop-speed-tolerance", 3000),
                     ("--can-id", 3, "motion", "velocity", "--speed", 5, "--seconds", 1, "--after", "stop"),
                     ("--can-id", 3, "motion", "position", "--target", 1000, "--relative", "--speed", 3000,
                      "--seconds", 1, "--after", "stop", "--stop-speed-tolerance", 5000)):
            with self.subTest(argv=argv):
                code, result, session = self.main(*argv)
                self.assertEqual(code, 1)
                self.assertIn(INVALID_THRESHOLD, result["error"])
                self.assertEqual(result["stage"], "arguments")
                session.assert_not_called()

    def test_cli_motion_preserve_is_unchanged(self):
        # --after preserve: no standstill confirmation on the normal path, so the rule does not apply.
        code, result, session = self.main("--can-id", 3, "motion", "velocity", "--speed", 5, "--seconds", 1,
                                          "--after", "preserve")
        session.assert_called_once()
        self.assertNotIn(INVALID_THRESHOLD, result["error"])

    def test_public_api_refuses_before_any_command(self):
        bench = Bench()
        drive = bench.add(3)
        bench.start()
        self.addCleanup(bench.close)
        session = jobs.connect(interface="virtual", channel="sim", can_id=3, bus=bench.bus(), timeout=.1,
                               stop_timeout=1, stop_stable_seconds=.05, stop_speed_tolerance=5000)
        self.addCleanup(session.close)
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            jobs.move_to(session, 3, 20000, relative=True, speed=3000, position_window=30000, stable_seconds=.1,
                         stable_tolerance=400, wait_timeout=5, after="preserve")
        self.assertEqual(drive.writes, [])
        self.assertIn(INVALID_THRESHOLD, session.api_log[-1]["response"]["error"])


class SimulationNoteTests(unittest.TestCase):
    """cleanroom (suggestion): simulation note states that each command starts with freshly powered-up simulated drives and does not share state across commands."""

    def test_note_says_each_command_starts_fresh(self):
        self.assertIn("freshly powered-up", co.SIMULATION_NOTE)
        self.assertIn("does not share state", co.SIMULATION_NOTE)


class OutputTests(unittest.TestCase):
    def test_emit_is_ascii(self):
        sample = "Parameter error: missing --counts-per-rev (0\u00b0)"
        with contextlib.redirect_stdout(io.StringIO()) as out:
            co.emit({"error": sample})
        out.getvalue().encode("ascii")
        self.assertEqual(json.loads(out.getvalue())["error"], sample)

    def test_help_prog_follows_the_entry(self):
        with patch.dict(os.environ, {"ZEROERR_PROG": "zeroerr.py canopen"}):
            self.assertEqual(co.parser().prog, "zeroerr.py canopen")


class ZeroSpeedIsNotComparedTests(unittest.TestCase):
    """Closeout review (suggestion): speed 0 means no motion, so the threshold comparison does not apply.
    Previously 'motion velocity --speed 0 --after stop' was rejected with an impossible prompt asking for a
    positive tolerance below 0."""

    def test_zero_speed_is_not_compared(self):
        co.check_speed_threshold(10, 0)
        co.check_speed_threshold(291, 0.0)
        co.check_speed_threshold(291, -0.0)

    def test_nonzero_speed_is_still_compared(self):
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            co.check_speed_threshold(10, 5)
        with self.assertRaisesRegex(ValueError, INVALID_THRESHOLD):
            co.check_speed_threshold(291, -291)

    def test_cli_zero_speed_motion_is_not_refused_by_the_threshold_rule(self):
        with contextlib.redirect_stdout(io.StringIO()) as out:
            co.main(["--interface", "virtual", "--channel", "3", "--can-id", "3", "motion", "velocity",
                     "--speed", "0", "--seconds", "0.5", "--after", "stop"])
        self.assertNotIn(INVALID_THRESHOLD, json.loads(out.getvalue()).get("error") or "")


if __name__ == "__main__":
    unittest.main()

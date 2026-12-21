import contextlib
import importlib.util
import inspect
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def load_example(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "examples" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


example = load_example("basic_ethercat")


class ExampleTests(unittest.TestCase):
    def test_existing_service_read_only(self):
        with patch.object(example.subprocess, "run", return_value=SimpleNamespace(returncode=0)) as run:
            self.assertEqual(example.main(["--interface", "en5", "--slave", "1"]), 0)
        self.assertEqual(run.call_count, 2)
        first, second = [c.args[0] for c in run.call_args_list]
        self.assertEqual(first[-1], "status")
        self.assertIn("DeviceName", second)
        self.assertEqual(second[second.index("state") + 1], "read")
        for command in (first, second):
            self.assertNotIn("connect", command)
            self.assertNotIn("motion", command)
            self.assertNotIn("close", command)

    def test_no_service_returns_without_direct_adapter_read(self):
        with patch.object(example.subprocess, "run", return_value=SimpleNamespace(returncode=1)) as run:
            self.assertEqual(example.main(["--interface", "en5"]), 1)
        self.assertEqual(run.call_count, 1)


# ---------------------------------------------------------------- J12 customer-program examples
# Offline only: argument parsing and --dry-run. The API loader is replaced so that a dry run that
# tried to import the protocol modules or open an adapter/service would fail the test.

def run_main(module, argv):
    out = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
        code = module.main(argv)
    return code, out.getvalue()


def exit_code(module, argv):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        try:
            module.main(argv)
        except SystemExit as exc:
            return exc.code
    return None


def without(argv, flag):
    index = argv.index(flag)
    return argv[:index] + argv[index + 2:]


def replaced(argv, flag, value):
    index = argv.index(flag)
    return argv[:index + 1] + [value] + argv[index + 2:]


class J12CanopenExampleTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_example("j12_canopen_client")
        self.tmp = tempfile.TemporaryDirectory()
        self.log = str(Path(self.tmp.name) / "out" / "j12_log.json")
        self.argv = ["--interface", "virtual", "--channel", "1", "--can-id", "1", "--counts", "4369",
                     "--speed", "2913", "--accel", "2913", "--decel", "2913", "--position-window", "728",
                     "--stable-seconds", "1", "--stable-tolerance", "291", "--wait-timeout", "10",
                     "--after", "stop", "--log", self.log]

    def tearDown(self):
        self.tmp.cleanup()

    def dry_run(self, argv):
        with patch.object(self.mod, "load_api", side_effect=AssertionError("dry run must not load the API")) as api:
            code, text = run_main(self.mod, argv)
        api.assert_not_called()
        self.assertEqual(code, 0)
        return json.loads(text)

    def test_dry_run_is_default_and_never_loads_api(self):
        plan = self.dry_run(self.argv)
        self.assertTrue(plan["dry_run"])
        self.assertFalse(plan["executed"])
        self.assertEqual([s["call"] for s in plan["steps"]],
                         ["connect", "read_state", "move_to", "move_to", "stop_axes", "save_log", "close"])
        self.assertFalse(Path(self.log).exists())
        self.assertFalse(Path(self.log).parent.exists())

    def test_plan_moves_relative_then_back_to_q0_and_stops(self):
        steps = self.dry_run(self.argv + ["--dry-run"])["steps"]
        first, second = steps[2]["kwargs"], steps[3]["kwargs"]
        self.assertEqual((first["target"], first["relative"], first["after"]), (4369, True, "preserve"))
        self.assertEqual((second["target"], second["relative"], second["after"]), ("q0", False, "preserve"))
        for kwargs in (first, second):
            self.assertEqual((kwargs["can_id"], kwargs["speed"], kwargs["position_window"]), (1, 2913, 728))
            self.assertEqual((kwargs["stable_seconds"], kwargs["wait_timeout"]), (1.0, 10.0))
            self.assertEqual((kwargs["accel"], kwargs["decel"], kwargs["stable_tolerance"]), (2913, 2913, 291))
        self.assertEqual(steps[4]["kwargs"], {"can_ids": [1]})
        self.assertEqual(steps[5]["kwargs"]["path"], self.log)

    def test_after_preserve_skips_stop_and_says_axis_stays_enabled(self):
        plan = self.dry_run(replaced(self.argv, "--after", "preserve"))
        self.assertNotIn("stop_axes", [s["call"] for s in plan["steps"]])
        self.assertIn("remain enabled", plan["end_state"])

    def test_virtual_interface_is_marked_simulated(self):
        self.assertTrue(self.dry_run(self.argv)["simulated_interface"])
        real = self.dry_run(replaced(replaced(self.argv, "--interface", "ecan"), "--channel", "0"))
        self.assertFalse(real["simulated_interface"])

    def test_required_arguments(self):
        for flag in ("--interface", "--channel", "--can-id", "--counts", "--speed", "--position-window",
                     "--stable-seconds", "--wait-timeout", "--after", "--log"):
            with self.subTest(flag=flag):
                self.assertEqual(exit_code(self.mod, without(self.argv, flag)), 2)

    def test_rejects_bad_values(self):
        for flag, value in (("--counts", "0"), ("--counts", "1.5"), ("--speed", "0"), ("--speed", "-5"),
                            ("--speed", "nan"), ("--can-id", "0"), ("--can-id", "128"),
                            ("--position-window", "-1"), ("--stable-seconds", "inf"),
                            ("--wait-timeout", "0"), ("--wait-timeout", "nan"), ("--after", "auto")):
            with self.subTest(flag=flag, value=value):
                self.assertEqual(exit_code(self.mod, replaced(self.argv, flag, value)), 2)

    def test_dry_run_and_execute_are_exclusive(self):
        self.assertEqual(exit_code(self.mod, self.argv + ["--dry-run", "--execute"]), 2)

    def test_existing_log_is_refused(self):
        Path(self.log).parent.mkdir(parents=True)
        Path(self.log).write_text("old evidence", encoding="utf-8")
        self.assertEqual(exit_code(self.mod, self.argv), 2)
        self.assertEqual(Path(self.log).read_text(encoding="utf-8"), "old evidence")

    def test_gcan_motion_needs_explicit_allow_control(self):
        gcan = replaced(replaced(self.argv, "--interface", "gcan212"), "--channel", "169.254.212.10:4001")
        self.assertEqual(exit_code(self.mod, gcan), 2)
        plan = self.dry_run(gcan + ["--gcan-allow-control"])
        options = plan["steps"][0]["kwargs"]
        self.assertIs(options["gcan_allow_control"], True)
        self.assertNotIn("local_address", options)  # omitted -> the toolkit binds the wired NIC itself (auto)

    def test_plan_matches_public_api_signatures(self):
        scripts = str(ROOT / "canopen/scripts")
        sys.path.insert(0, scripts)
        try:
            import motion_jobs
        except ImportError as exc:  # CANopen dependencies not installed in this interpreter
            self.skipTest(f"motion_jobs not importable: {exc}")
        finally:
            sys.path.remove(scripts)
        steps = self.dry_run(self.argv)["steps"]
        for step in steps:
            if step["call"] == "close":
                continue
            kwargs = dict(step["kwargs"])
            if kwargs.get("target") == "q0":
                kwargs["target"] = 0
            function = getattr(motion_jobs, step["call"])
            if step["call"] == "connect":
                inspect.signature(function).bind(**kwargs)
            else:
                inspect.signature(function).bind(object(), **kwargs)
        after = inspect.signature(motion_jobs.move_to).parameters["after"]
        self.assertIs(after.kind, inspect.Parameter.KEYWORD_ONLY)
        self.assertIs(after.default, inspect.Parameter.empty)


class J12EthercatExampleTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_example("j12_ethercat_client")
        self.tmp = tempfile.TemporaryDirectory()
        self.log = str(Path(self.tmp.name) / "out" / "j12_log.json")
        self.argv = ["--interface", "en5", "--slave", "1", "--counts", "4369", "--speed", "2913",
                     "--accel", "2913", "--decel", "2913", "--position-window", "728", "--stable-seconds", "1",
                     "--stable-window", "291", "--timeout", "10", "--stop-window", "291",
                     "--stop-speed-window", "291", "--stop-seconds", "1",
                     "--stop-timeout", "5", "--after", "stop", "--log", self.log]

    def tearDown(self):
        self.tmp.cleanup()

    def dry_run(self, argv):
        with patch.object(self.mod, "load_api", side_effect=AssertionError("dry run must not load the API")) as api:
            code, text = run_main(self.mod, argv)
        api.assert_not_called()
        self.assertEqual(code, 0)
        return json.loads(text)

    def test_dry_run_is_default_and_never_loads_api(self):
        plan = self.dry_run(self.argv)
        self.assertTrue(plan["dry_run"])
        self.assertFalse(plan["executed"])
        self.assertEqual([s["call"] for s in plan["steps"]],
                         ["status", "move_wait", "move_wait", "stop", "save_log"])
        self.assertEqual(plan["service"], {"port": 8792, "interface": "en5"})
        self.assertFalse(Path(self.log).parent.exists())

    def test_plan_moves_relative_then_back_to_q0_and_stops(self):
        steps = self.dry_run(self.argv + ["--dry-run", "--port", "18890"])["steps"]
        first, second = steps[1]["kwargs"], steps[2]["kwargs"]
        self.assertEqual((first["target"], first["relative"], first["after"]), (4369, True, "preserve"))
        self.assertEqual((second["target"], second["relative"], second["after"]), ("q0", False, "preserve"))
        for kwargs in (first, second):
            self.assertEqual((kwargs["slave"], kwargs["speed"], kwargs["position_window"]), (1, 2913, 728))
            self.assertEqual((kwargs["stable_seconds"], kwargs["timeout"], kwargs["stable_window"]), (1.0, 10.0, 291))
            self.assertEqual((kwargs["accel"], kwargs["decel"]), (2913, 2913))
            self.assertEqual(kwargs["stop_speed_window"], 291.0)  # R2-1 decision: position jobs need it too
        # R2-1 decision (2026-10-22): the stop step carries the speed threshold (0.2°/s ≈ 291 count/s).
        self.assertEqual(steps[3]["kwargs"],
                         {"slave": 1, "stop_window": 291, "stop_speed_window": 291.0, "stop_seconds": 1.0,
                          "stop_timeout": 5.0})

    def test_after_preserve_skips_stop(self):
        plan = self.dry_run(replaced(self.argv, "--after", "preserve"))
        self.assertNotIn("stop", [s["call"] for s in plan["steps"]])
        self.assertIn("remain enabled", plan["end_state"])

    def test_virtual_interface_is_marked_simulated(self):
        self.assertFalse(self.dry_run(self.argv)["simulated_interface"])
        self.assertTrue(self.dry_run(replaced(self.argv, "--interface", "virtual:1"))["simulated_interface"])

    def test_required_arguments(self):
        for flag in ("--interface", "--slave", "--counts", "--speed", "--position-window", "--stable-seconds",
                     "--timeout", "--stop-window", "--stop-speed-window", "--after", "--log"):
            with self.subTest(flag=flag):
                self.assertEqual(exit_code(self.mod, without(self.argv, flag)), 2)

    def test_rejects_bad_values(self):
        for flag, value in (("--counts", "0"), ("--speed", "0"), ("--speed", "inf"), ("--slave", "0"),
                            ("--position-window", "-1"), ("--timeout", "nan"), ("--stop-window", "-2"),
                            ("--stop-speed-window", "-1"), ("--stop-speed-window", "nan"),
                            ("--stop-timeout", "11"), ("--after", "keep")):
            with self.subTest(flag=flag, value=value):
                self.assertEqual(exit_code(self.mod, replaced(self.argv, flag, value)), 2)

    def test_dry_run_and_execute_are_exclusive(self):
        self.assertEqual(exit_code(self.mod, self.argv + ["--execute", "--dry-run"]), 2)

    def test_existing_log_is_refused(self):
        Path(self.log).parent.mkdir(parents=True)
        Path(self.log).write_text("old evidence", encoding="utf-8")
        self.assertEqual(exit_code(self.mod, self.argv), 2)
        self.assertEqual(Path(self.log).read_text(encoding="utf-8"), "old evidence")

    def test_plan_matches_public_api_signatures(self):
        scripts = str(ROOT / "ethercat/scripts")
        sys.path.insert(0, scripts)
        try:
            from ethercat_runtime import Client
        except ImportError as exc:
            self.skipTest(f"ethercat_runtime not importable: {exc}")
        finally:
            sys.path.remove(scripts)
        client = Client(port=1, interface="en5")  # never called: only signatures are bound
        for step in self.dry_run(self.argv)["steps"]:
            kwargs = dict(step["kwargs"])
            if kwargs.get("target") == "q0":
                kwargs["target"] = 0
            inspect.signature(getattr(client, step["call"])).bind(**kwargs)
        after = inspect.signature(Client.move_wait).parameters["after"]
        self.assertIs(after.kind, inspect.Parameter.KEYWORD_ONLY)
        self.assertIs(after.default, inspect.Parameter.empty)

    # R2-1 decision (2026-10-22): standstill confirmation always requires both position window and speed threshold;
    # examples must pass --stop-speed-window to every stop and both position jobs (the job standstill window defaults
    # to stable_window, while stop_speed_window has no default).
    def fake_client(self, calls, move_error=None):
        class FakeClient:
            def __init__(self, port, interface):
                calls.append(("init", {"port": port, "interface": interface}))

            def status(self, slave):
                calls.append(("status", {"slave": slave}))
                return {"ok": True, "simulated": True, "pdo": {"valid": True, "Pos": 100, "Statusword": 0x1637}}

            def move_wait(self, **kwargs):
                calls.append(("move_wait", kwargs))
                if move_error:
                    raise move_error
                return {"ok": True, "simulated": True}

            def stop(self, **kwargs):
                calls.append(("stop", kwargs))
                return {"ok": True, "halt_sent": True, "stopped": True, "simulated": True}

            def save_log(self, path):
                calls.append(("save_log", {"path": path}))
                return path
        return FakeClient

    def test_execute_passes_the_speed_threshold_to_every_stop_and_job(self):
        calls = []
        with patch.object(self.mod, "load_api", return_value=self.fake_client(calls)):
            code, text = run_main(self.mod, self.argv + ["--execute"])
        self.assertEqual(code, 0, text)
        self.assertTrue(json.loads(text)["ok"])
        moves = [kwargs for name, kwargs in calls if name == "move_wait"]
        stops = [kwargs for name, kwargs in calls if name == "stop"]
        self.assertEqual(len(moves), 2)
        self.assertTrue(all(kwargs["stop_speed_window"] == 291.0 for kwargs in moves))
        self.assertEqual(moves[1]["target"], 100)  # q0 read in step 1
        self.assertEqual(stops, [{"slave": 1, "stop_window": 291, "stop_speed_window": 291.0, "stop_seconds": 1.0,
                                  "stop_timeout": 5.0}])

    def test_error_stop_carries_the_speed_threshold_too(self):
        calls = []
        with patch.object(self.mod, "load_api", return_value=self.fake_client(calls, RuntimeError("service interrupted (simulated)"))):
            code, text = run_main(self.mod, self.argv + ["--execute"])
        self.assertEqual(code, 1)
        self.assertIn("service interrupted", json.loads(text)["error"])
        stops = [kwargs for name, kwargs in calls if name == "stop"]
        self.assertEqual([s["stop_speed_window"] for s in stops], [291.0])  # stop_on_error


# ---------------------------------------------------------------- R2-4: J12 examples enforce UTF-8 output
# On legacy Windows pipes stdout/stderr may default to GBK; examples must reconfigure streams to UTF-8 at the start
# of main like other entrypoints so dry-run plans (note/end_state/on_error) and argument errors never garble.

def run_on_gbk_streams(module, argv):
    """Run main with stdout/stderr wrapped as GBK streams (simulating legacy Windows pipes)."""
    out_raw, err_raw = io.BytesIO(), io.BytesIO()
    out = io.TextIOWrapper(out_raw, encoding="gbk")
    err = io.TextIOWrapper(err_raw, encoding="gbk")
    with patch.object(sys, "stdout", out), patch.object(sys, "stderr", err):
        try:
            code = module.main(argv)
        except SystemExit as exc:
            code = exc.code
        out.flush()
        err.flush()
    return {"code": code, "stdout": out_raw.getvalue(), "stderr": err_raw.getvalue(),
            "encodings": (out.encoding, err.encoding)}


class J12Utf8OutputMixin:
    base = None  # Reuse offline arguments (setUp/tearDown) from the paired example test class

    def setUp(self):
        self.base.setUp(self)

    def tearDown(self):
        self.base.tearDown(self)

    def test_dry_run_plan_is_utf8_on_gbk_console(self):
        with patch.object(self.mod, "load_api", side_effect=AssertionError("dry run must not load the API")):
            run = run_on_gbk_streams(self.mod, self.argv)
        self.assertEqual(run["code"], 0)
        self.assertEqual(run["encodings"], ("utf-8", "utf-8"))
        plan = json.loads(run["stdout"].decode("utf-8"))  # Strict UTF-8 decode; non-UTF-8 GBK bytes would fail here
        self.assertTrue(plan["end_state"].startswith("stop:"))  # Both examples use --after stop in argv
        self.assertIn("without retrying", plan["on_error"])
        self.assertTrue(any("Move +4369 counts relative to q0" in step["note"] for step in plan["steps"]))

    def test_argument_error_is_utf8_on_gbk_console(self):
        Path(self.log).parent.mkdir(parents=True)
        Path(self.log).write_text("old evidence", encoding="utf-8")
        run = run_on_gbk_streams(self.mod, self.argv)
        self.assertEqual(run["code"], 2)
        self.assertIn("Log file already exists; refusing to overwrite", run["stderr"].decode("utf-8"))

    def test_piped_dry_run_with_gbk_io_encoding_is_utf8(self):
        # Run real __main__ through a pipe with PYTHONIOENCODING=gbk (dry-run only; touches no hardware).
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONUTF8", "PYTHONIOENCODING")}
        env["PYTHONIOENCODING"] = "gbk"
        script = ROOT / "examples" / f"{self.mod.__name__}.py"
        done = subprocess.run([sys.executable, "-B", str(script), *self.argv], capture_output=True,
                              env=env, cwd=self.tmp.name, timeout=60)
        self.assertEqual(done.returncode, 0, done.stderr)
        plan = json.loads(done.stdout.decode("utf-8"))
        self.assertTrue(plan["dry_run"])
        self.assertIn("without retrying", plan["on_error"])
        self.assertFalse(Path(self.log).exists())


class J12CanopenUtf8OutputTests(J12Utf8OutputMixin, unittest.TestCase):
    base = J12CanopenExampleTests


class J12EthercatUtf8OutputTests(J12Utf8OutputMixin, unittest.TestCase):
    base = J12EthercatExampleTests


if __name__ == "__main__":
    unittest.main()

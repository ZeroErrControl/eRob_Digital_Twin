"""ECAN loading/CRT output tests; SDK device calls are always mocked.

ECAN_TEST_CRT_PATH may name an existing trusted VC++ 2013 runtime for the
Windows subprocess test. It is only loaded in place, never copied or shipped.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import textwrap
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "canopen/scripts"))
sys.path.insert(0, str(ROOT / "scripts"))
import ecan_bus
import selfcheck


class DllLoadingTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.dll = Path(self.folder.name) / "sdk.dll"
        self.dll.write_bytes(b"mocked SDK")

    def test_probe_loads_library_without_calling_any_device_api(self):
        library = Mock()
        with patch.object(ecan_bus.c, "WinDLL", return_value=library, create=True) as load:
            result = ecan_bus.probe_dll(self.dll)
        load.assert_called_once_with(str(self.dll))
        self.assertEqual(library.mock_calls, [])
        self.assertFalse(result["hardware_opened"])

    def test_missing_sdk_is_not_misdiagnosed_as_runtime(self):
        with patch.object(ecan_bus.c, "WinDLL", create=True) as load:
            with self.assertRaises(ecan_bus.ECanLibraryError) as caught:
                ecan_bus.load_dll(Path(self.folder.name) / "missing.dll")
        load.assert_not_called()
        self.assertEqual(caught.exception.reason, "sdk_missing")

    def test_ctypes_file_not_found_without_winerror_reports_vc2013(self):
        # Real Python 3.11 ctypes loses WinError 126 when raising this error.
        for bits, arch in ((32, "x86"), (64, "x64")):
            with self.subTest(bits=bits), \
                    patch.object(ecan_bus.c, "sizeof", return_value=bits // 8), \
                    patch.object(ecan_bus.c, "WinDLL", side_effect=FileNotFoundError("dependency"), create=True), \
                    patch.object(ecan_bus.c, "CDLL", side_effect=FileNotFoundError("msvcr120")):
                with self.assertRaises(ecan_bus.ECanLibraryError) as caught:
                    ecan_bus.load_dll(self.dll)
                self.assertEqual(caught.exception.reason, "vc2013_runtime")
                self.assertIn("Visual C++ 2013", caught.exception.advice)
                self.assertIn(f"vcredist_{arch}.exe", caught.exception.advice)
                self.assertIn("Office", caught.exception.advice)

    def test_wrong_architecture_keeps_193_separate(self):
        error = OSError("bad executable format")
        error.winerror = 193
        with patch.object(ecan_bus.c, "WinDLL", side_effect=error, create=True), \
                patch.object(ecan_bus.c, "CDLL") as runtime:
            with self.assertRaises(ecan_bus.ECanLibraryError) as caught:
                ecan_bus.load_dll(self.dll)
        runtime.assert_not_called()
        self.assertEqual(caught.exception.reason, "sdk_architecture")

    def test_another_missing_dependency_does_not_claim_vc2013_missing(self):
        with patch.object(ecan_bus.c, "WinDLL", side_effect=FileNotFoundError("dependency"), create=True), \
                patch.object(ecan_bus.c, "CDLL", return_value=Mock()):
            with self.assertRaises(ecan_bus.ECanLibraryError) as caught:
                ecan_bus.load_dll(self.dll)
        self.assertEqual(caught.exception.reason, "sdk_load")


class CrtScopeTests(unittest.TestCase):
    def crt(self):
        crt = Mock()
        crt.fflush.return_value = 0
        crt._dup.return_value = 9
        crt._dup2.return_value = 0
        crt._close.return_value = 0
        return crt

    def test_body_error_and_interrupt_restore_before_propagating(self):
        for error in (RuntimeError("InitCAN failed"), KeyboardInterrupt()):
            with self.subTest(error=type(error)), patch.object(ecan_bus, "_sdk_crt", return_value=self.crt()) as load:
                with self.assertRaises(type(error)):
                    with ecan_bus.sdk_stdout_to_stderr():
                        raise error
                crt = load.return_value
                self.assertEqual(crt._dup2.call_args_list[0].args, (2, 1))
                self.assertEqual(crt._dup2.call_args_list[1].args, (9, 1))
                self.assertEqual(crt.fflush.call_count, 2)
                crt._close.assert_called_once_with(9)

    def test_failed_redirect_does_not_enter_body_and_still_restores(self):
        crt, body = self.crt(), Mock()
        crt._dup2.side_effect = [-1, 0]
        with patch.object(ecan_bus, "_sdk_crt", return_value=crt):
            with self.assertRaisesRegex(RuntimeError, "device not opened"):
                with ecan_bus.sdk_stdout_to_stderr():
                    body()
        body.assert_not_called()
        self.assertEqual(crt._dup2.call_args_list[-1].args, (9, 1))
        crt._close.assert_called_once_with(9)

    def test_flush_failure_still_restores_and_closes_backup(self):
        crt = self.crt()
        crt.fflush.side_effect = [0, -1]
        with patch.object(ecan_bus, "_sdk_crt", return_value=crt):
            with self.assertRaisesRegex(RuntimeError, "failed to flush native output"):
                with ecan_bus.sdk_stdout_to_stderr():
                    pass
        self.assertEqual(crt._dup2.call_args_list[-1].args, (9, 1))
        crt._close.assert_called_once_with(9)

    def test_restore_failure_preserves_original_error_in_message(self):
        crt = self.crt()
        crt._dup2.side_effect = [0, -1]
        with patch.object(ecan_bus, "_sdk_crt", return_value=crt):
            with self.assertRaisesRegex(RuntimeError, "InitCAN failed") as caught:
                with ecan_bus.sdk_stdout_to_stderr():
                    raise ValueError("InitCAN failed")
        self.assertIn("failed to restore native stdout", str(caught.exception))
        self.assertIsInstance(caught.exception.__cause__, ValueError)
        crt._close.assert_called_once_with(9)


class SelfcheckDllTests(unittest.TestCase):
    def test_ethercat_only_never_probes_ecan(self):
        from test_selfcheck import FakeNpcapHost, args, machine
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)):
            with patch.object(selfcheck, "probe_ecan_dll") as probe:
                report = selfcheck.run(args(ethercat=True))
        probe.assert_not_called()
        self.assertEqual(report["verdict"], "ok")

    def test_runtime_failure_changes_whole_windows_can_verdict(self):
        from test_selfcheck import FakeNpcapHost, args, machine
        error = ecan_bus.ECanLibraryError("MSVCR120.dll missing", reason="vc2013_runtime",
                                         advice="Visual C++ 2013 x64", path="sdk.dll")
        with machine("win32", FakeNpcapHost()):
            with patch.object(selfcheck, "probe_ecan_dll", side_effect=error):
                report = selfcheck.run(args())
        self.assertFalse(report["ok"])
        self.assertEqual(report["verdict"], "fail")

    def test_success_is_explicitly_not_a_hardware_test(self):
        with patch.object(selfcheck, "module_present", return_value=True), \
                patch.object(selfcheck, "probe_ecan_dll", return_value={
                    "path": "sdk.dll", "python_bits": 64, "hardware_opened": False}):
            row = selfcheck.check_ecan_dll()
        self.assertEqual(row["level"], "ok")
        self.assertFalse(row["hardware_opened"])

    def test_missing_runtime_blocks_windows_can_readiness(self):
        error = ecan_bus.ECanLibraryError("MSVCR120.dll missing", reason="vc2013_runtime",
                                         advice="Visual C++ 2013 x64", path="sdk.dll")
        with patch.object(selfcheck, "module_present", return_value=True), \
                patch.object(selfcheck, "probe_ecan_dll", side_effect=error):
            row = selfcheck.check_ecan_dll()
        self.assertEqual(row["level"], "fail")
        self.assertTrue(row["required"])
        self.assertEqual(row["reason"], "vc2013_runtime")
        self.assertIn("learn.microsoft.com", row["url"])

    def test_missing_python_can_does_not_import_the_backend(self):
        with patch.object(selfcheck, "module_present", return_value=False), \
                patch.object(selfcheck, "probe_ecan_dll") as probe:
            row = selfcheck.check_ecan_dll()
        probe.assert_not_called()
        self.assertNotEqual(row["level"], "ok")


class NativeOutputTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform == "win32", "Windows CRT subprocess only")
    def test_real_crt_with_fake_sdk_success_and_failure(self):
        runtime = os.environ.get("ECAN_TEST_CRT_PATH", "msvcr120.dll")
        # Child loads only the CRT. ECan SDK methods below are Python mocks.
        script = textwrap.dedent(r'''
            import ctypes as c, json, os, sys
            from pathlib import Path
            from unittest.mock import Mock, patch
            try:
                crt = c.CDLL(sys.argv[2])
            except OSError:
                raise SystemExit(77)
            sys.path.insert(0, str(Path(sys.argv[1]) / "canopen/scripts"))
            import ecan_bus
            crt.printf.argtypes, crt.printf.restype = [c.c_char_p], c.c_int
            crt.fflush.argtypes, crt.fflush.restype = [c.c_void_p], c.c_int
            outcomes = []
            for fail in (False, True):
                api = Mock()
                api.OpenDevice.return_value = 1
                api.CloseDevice.return_value = 1
                api.StartCAN.return_value = 1
                def init(*args):
                    crt.printf(b"deviceind=0,setbaud=0\n")
                    # Exercise another handle allocation while redirection is active.
                    descriptor = os.open(os.devnull, os.O_WRONLY)
                    os.close(descriptor)
                    return 0 if fail else 1
                api.InitCAN.side_effect = init
                with patch.object(ecan_bus, "load_dll", return_value=api):
                    try:
                        bus = ecan_bus.ECanBus()
                        bus.shutdown()
                        outcomes.append("ok")
                    except Exception as exc:
                        outcomes.append(str(exc))
                assert api.CloseDevice.call_count == 1
                api.Transmit.assert_not_called()
                api.Receive.assert_not_called()
            print(json.dumps({"outcomes": outcomes}), flush=True)
            crt.printf(b'{"native_stdout_restored": true}\n')
            crt.fflush(None)
        ''')
        result = subprocess.run([sys.executable, "-c", script, str(ROOT), runtime],
                                capture_output=True, text=True, encoding="utf-8", timeout=15)
        if result.returncode == 77:
            self.skipTest("VC++ 2013 runtime is not available; mocked scope tests still run")
        self.assertEqual(result.returncode, 0, result.stderr)
        lines = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertEqual(lines[0]["outcomes"][0], "ok")
        self.assertIn("InitCAN", lines[0]["outcomes"][1])
        self.assertTrue(lines[1]["native_stdout_restored"])
        self.assertEqual(result.stderr.count("deviceind=0,setbaud=0"), 2)


if __name__ == "__main__":
    unittest.main()

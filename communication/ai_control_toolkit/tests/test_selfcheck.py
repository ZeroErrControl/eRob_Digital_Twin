"""Offline tests for selfcheck: Windows and macOS branches are fully mocked; installs nothing, changes nothing, touches no hardware."""
import contextlib
import io
import json
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import netcheck
import selfcheck
import zeroerr
from test_netcheck import FakeHost, MAC_INDEX, fake_socket

VERSIONS = {"canopen": "2.4.1", "python-can": "4.6.1", "pyserial": "3.5", "pysoem": "1.1.13"}
MODULES = {"canopen": "canopen", "can": "python-can", "serial": "pyserial", "pysoem": "pysoem"}


class FakeNpcapHost(FakeHost):
    def __init__(self, service="Running", sysctl=None, **kwargs):
        super().__init__(**kwargs)
        self.service, self.sysctl = service, sysctl or {}

    def __call__(self, command, timeout=15):
        if command[0].endswith("powershell.exe") and "Get-Service npcap" in command[-1]:
            self.commands.append(list(command))
            return 0, self.service + "\n", ""
        if command[0] == "/usr/sbin/sysctl":
            self.commands.append(list(command))
            value = self.sysctl.get(command[-1])
            return (0, value + "\n", "") if value is not None else (1, "", "unknown oid")
        return super().__call__(command, timeout)


def args(gateway=None, ethercat=False, no_connect=True):
    return SimpleNamespace(gateway=gateway, ethercat=ethercat, no_connect=no_connect)


@contextlib.contextmanager
def machine(platform_name, host, installed=VERSIONS, python=None, files=(), bpf_access=False, euid=501,
            venv=True):
    python = python or {"version": (3, 11, 9), "bits": 64,
                        "machine": "arm64" if platform_name == "darwin" else "AMD64", "executable": "/venv/python"}
    installed = dict(installed)
    with contextlib.ExitStack() as stack:
        stack.enter_context(patch.object(netcheck, "current_platform", return_value=platform_name))
        stack.enter_context(patch.object(netcheck, "_run", side_effect=host))
        stack.enter_context(patch.object(netcheck.socket, "if_nametoindex", side_effect=lambda n: MAC_INDEX[n],
                                         create=True))
        stack.enter_context(patch.object(selfcheck, "python_info", return_value=python))
        stack.enter_context(patch.object(selfcheck, "module_present",
                                         side_effect=lambda m: MODULES[m] in installed))
        stack.enter_context(patch.object(selfcheck, "installed_version", side_effect=installed.get))
        # Keep this host fixture offline: real DLL loading has its own isolated tests.
        stack.enter_context(patch.object(selfcheck, "probe_ecan_dll", return_value={
            "path": "mock ECAN SDK", "python_bits": python["bits"], "hardware_opened": False}))
        stack.enter_context(patch.object(selfcheck, "exists", side_effect=lambda p: any(
            p.replace("\\", "/").endswith(f) for f in files)))
        stack.enter_context(patch.object(selfcheck.glob, "glob", return_value=["/dev/bpf0", "/dev/bpf1"]))
        stack.enter_context(patch.object(selfcheck.os, "access", return_value=bpf_access))
        stack.enter_context(patch.object(selfcheck.os, "geteuid", return_value=euid, create=True))
        stack.enter_context(patch.object(netcheck.socket, "socket", side_effect=AssertionError("must not connect")))
        # 2026-10-22 release cleanup added the venv check: mock in_virtualenv=True by default so tests are interpreter-independent.
        stack.enter_context(patch.object(selfcheck, "in_virtualenv", return_value=venv))
        yield


def by_id(report):
    return {row["id"]: row for row in report["items"]}


class WindowsSelfcheckTests(unittest.TestCase):
    def test_ethercat_ready_machine(self):
        host = FakeNpcapHost()
        with machine("win32", host, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(ethercat=True))
        self.assertEqual(report["verdict"], "ok")
        self.assertTrue(report["ok"])
        self.assertEqual(by_id(report)["npcap"]["level"], "ok")
        self.assertEqual(by_id(report)["wired"]["level"], "ok")
        self.assertEqual(report["next_command"][-1], "detect")
        self.assertFalse(report["changes_made"])
        host.assert_read_only(self)

    def test_ethercat_without_npcap_fails_and_points_to_installer(self):
        with machine("win32", FakeNpcapHost(service="missing")):
            report = selfcheck.run(args(ethercat=True))
        npcap = by_id(report)["npcap"]
        self.assertEqual(npcap["level"], "fail")
        self.assertIn("npcap.com", npcap["url"])
        self.assertIn("WinPcap API-compatible", npcap["advice"])
        self.assertEqual(report["verdict"], "fail")

    def test_npcap_without_compat_dll_is_reported(self):
        with machine("win32", FakeNpcapHost(), files=("System32/Npcap/wpcap.dll",)):
            report = selfcheck.run(args(ethercat=True))
        self.assertIn("without 'WinPcap API-compatible Mode'", by_id(report)["npcap"]["advice"])

    def test_can_only_machine_does_not_require_ethercat_parts(self):
        installed = {k: v for k, v in VERSIONS.items() if k != "pysoem"}
        with machine("win32", FakeNpcapHost(service="missing"), installed=installed):
            report = selfcheck.run(args())
        rows = by_id(report)
        self.assertEqual(report["verdict"], "ok")
        self.assertFalse(rows["dep:pysoem"]["required"])
        self.assertEqual(rows["dep:pysoem"]["level"], "ok")
        self.assertFalse(rows["npcap"]["required"])
        self.assertEqual(report["next_command"][-1], "detect")

    def test_missing_canopen_fails_with_install_suggestion_not_executed(self):
        installed = {k: v for k, v in VERSIONS.items() if k != "canopen"}
        host = FakeNpcapHost()
        with machine("win32", host, installed=installed):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["dep:canopen"]["level"], "fail")
        # Updated expectation (2026-10-22 cleanroom-3.11/3.14): requirements path is absolute so it works from any cwd.
        self.assertEqual(report["next_command"][-4:], ["pip", "install", "-r",
                                                       str(selfcheck.ROOT / "canopen" / "requirements.txt")])
        self.assertFalse(any("pip" in " ".join(c) for c in host.commands))

    def test_version_mismatch_warns(self):
        with machine("win32", FakeNpcapHost(), installed={**VERSIONS, "python-can": "4.0.0"}):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["dep:python-can"]["level"], "warn")
        self.assertEqual(report["verdict"], "warn")
        self.assertTrue(report["ok"])

    def test_32bit_python_blocks_only_ethercat(self):
        python = {"version": (3, 11, 9), "bits": 32, "machine": "AMD64", "executable": "py"}
        with machine("win32", FakeNpcapHost(), python=python, files=("System32/wpcap.dll",)):
            self.assertEqual(by_id(selfcheck.run(args()))["python"]["level"], "warn")
            self.assertEqual(by_id(selfcheck.run(args(ethercat=True)))["python"]["level"], "fail")

    def test_old_python_fails(self):
        python = {"version": (3, 9, 18), "bits": 64, "machine": "AMD64", "executable": "py"}
        with machine("win32", FakeNpcapHost(), python=python):
            self.assertEqual(by_id(selfcheck.run(args()))["python"]["level"], "fail")

    def test_gateway_ready_gives_probe_command(self):
        with machine("win32", FakeNpcapHost()):
            report = selfcheck.run(args(gateway="169.254.212.10"))
        self.assertEqual(by_id(report)["gateway"]["level"], "ok")
        self.assertEqual(report["gateway_check"]["status"], "ready")
        self.assertEqual(report["next_command"][-1], "gateway-probe")
        self.assertIn("--interface-index", report["next_command"])

    def test_gateway_connect_test_uses_netcheck(self):
        factory, sock = fake_socket()
        with machine("win32", FakeNpcapHost()):
            with patch.object(netcheck.socket, "socket", factory):
                report = selfcheck.run(args(gateway="169.254.212.10", no_connect=False))
        sock.connect.assert_called_once_with(("169.254.212.10", 4001))
        sock.sendall.assert_not_called()
        self.assertTrue(report["gateway_check"]["tcp_check"]["connected"])

    def test_gateway_not_ready_fails_with_guide(self):
        with machine("win32", FakeNpcapHost()):
            report = selfcheck.run(args(gateway="192.168.1.10"))
        self.assertEqual(by_id(report)["gateway"]["level"], "fail")
        self.assertIn("setup_guide", report["gateway_check"])
        self.assertEqual(report["verdict"], "fail")
        self.assertIn("gateway-check", report["next_command"])


class MacSelfcheckTests(unittest.TestCase):
    def test_native_arm64_mac_ready_for_gcan(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1", "sysctl.proc_translated": "0"})
        installed = {k: v for k, v in VERSIONS.items() if k != "pysoem"}
        with machine("darwin", host, installed=installed):
            report = selfcheck.run(args())
        rows = by_id(report)
        self.assertEqual(rows["architecture"]["level"], "ok")
        self.assertEqual(rows["bpf"]["level"], "ok")
        self.assertFalse(rows["bpf"]["required"])
        self.assertNotIn("npcap", rows)
        self.assertEqual(report["verdict"], "ok")
        self.assertTrue(any("Local Network" in note for note in report["notes"]))
        self.assertEqual(report["next_command"][-3:], ["gateway-check", "--gateway", netcheck.PLANNED_GATEWAY])
        host.assert_read_only(self)

    def test_rosetta_python_on_apple_silicon_fails(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1", "sysctl.proc_translated": "1"})
        python = {"version": (3, 11, 9), "bits": 64, "machine": "x86_64", "executable": "/usr/local/bin/python3"}
        with machine("darwin", host, python=python):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["architecture"]["level"], "fail")
        self.assertIn("arm64", by_id(report)["architecture"]["advice"])
        self.assertEqual(report["verdict"], "fail")

    def test_intel_mac_x86_64_is_native(self):
        host = FakeNpcapHost(sysctl={})
        python = {"version": (3, 11, 9), "bits": 64, "machine": "x86_64", "executable": "/usr/local/bin/python3"}
        with machine("darwin", host, python=python):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["architecture"]["level"], "ok")
        self.assertIn("Intel", by_id(report)["architecture"]["detail"])

    def test_ethercat_on_mac_requires_bpf_access(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        with machine("darwin", host, bpf_access=False):
            report = selfcheck.run(args(ethercat=True))
        bpf = by_id(report)["bpf"]
        self.assertEqual(bpf["level"], "fail")
        self.assertEqual(bpf["command"][0], "sudo")
        with machine("darwin", host, bpf_access=True):
            self.assertEqual(by_id(selfcheck.run(args(ethercat=True)))["bpf"]["level"], "ok")

    def test_mac_gateway_check_uses_usb_lan(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        with machine("darwin", host):
            report = selfcheck.run(args(gateway="169.254.212.10"))
        self.assertEqual(report["gateway_check"]["selected"]["interface_index"], 22)
        self.assertIn("--local-address", report["next_command"])

    def test_mac_without_wired_link_warns_for_can_but_fails_for_ethercat(self):
        listing = "en0: flags=8863<UP,BROADCAST,RUNNING> mtu 1500\n\tinet 192.168.1.142 netmask 0xfffffc00\n\tstatus: active\n"
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"}, ifconfig=listing)
        with machine("darwin", host, bpf_access=True):
            self.assertEqual(by_id(selfcheck.run(args()))["wired"]["level"], "warn")
            self.assertEqual(by_id(selfcheck.run(args(ethercat=True)))["wired"]["level"], "fail")


class SelfcheckEntryTests(unittest.TestCase):
    def test_entry_prints_json_and_exit_code(self):
        buffer = io.StringIO()
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)), contextlib.redirect_stdout(buffer):
            code = zeroerr.main(["selfcheck", "--ethercat"])
        report = json.loads(buffer.getvalue())
        self.assertEqual(code, 0)
        self.assertEqual(report["verdict"], "ok")
        self.assertTrue(all(row["level"] in ("ok", "warn", "fail") for row in report["items"]))
        self.assertTrue(report["next_command_text"])


if __name__ == "__main__":
    unittest.main()

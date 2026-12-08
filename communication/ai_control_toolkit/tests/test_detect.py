import sys
from pathlib import Path
import unittest
from unittest.mock import patch
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr
from zeroerr import classify, ethercat_requirements, parse_macos_ports, can_discovery


class DetectTests(unittest.TestCase):
    def setUp(self):
        self.env = {"platform": "win32", "python_bits": 64, "npcap": "Running",
                    "pcap_api": True, "pysoem": True, "wired": [{"InterfaceGuid": "{nic}"}]}
        self.ec = [{"ok": True, "interface": "{nic}", "slaves": [{"slave": 1, "name": "ZeroErr"}]}]
        adapter = patch.object(zeroerr, "can_adapter_config", return_value={
            "channel": 0, "device_type": 4, "device_index": 0, "bitrate": 1000000})
        adapter.start()
        self.addCleanup(adapter.stop)

    def test_canopen_default(self):
        result = classify(self.env, {"responding_ids": [3]}, [])
        self.assertEqual(result["selected"]["transport"], "canopen")
        self.assertEqual(result["selected"]["protocol"], "canopen")
        self.assertEqual(result["selected"]["can_id"], 3)
        self.assertEqual(result["next_command"][-3:], ["ProductCode", "Statusword", "ErrorCode"])

    def test_ethercat(self):
        result = classify(self.env, {}, self.ec)
        self.assertEqual(result["status"], "ready")
        self.assertEqual(result["selected"]["transport"], "ethercat")
        self.assertEqual(result["next_command"][-1], "connect")

    def test_missing_npcap_recommends_install(self):
        self.env.update(npcap="missing", pcap_api=False)
        result = classify(self.env, {}, [])
        self.assertEqual(result["status"], "ethercat_setup_required")
        self.assertIsNone(result["selected"])
        self.assertIn("npcap.com", result["ethercat_environment"]["requirements"][0]["url"])

    def test_missing_pysoem(self):
        self.env["pysoem"] = False
        self.assertEqual(ethercat_requirements(self.env)[0]["component"], "pysoem")

    def test_canopen_works_without_ethercat_dependencies(self):
        self.env.update(npcap="missing", pcap_api=False, pysoem=False)
        self.assertEqual(classify(self.env, {"responding_ids": [4]}, [])["status"], "ready")

    def test_two_transports_need_selection(self):
        result = classify(self.env, {"responding_ids": [3]}, self.ec)
        self.assertEqual(result["status"], "select_device")
        self.assertIsNone(result["selected"])

    def test_multiple_can_ids(self):
        self.assertEqual(classify(self.env, {"responding_ids": [3, 4]}, [])["status"], "select_device")

    def test_link_alone_is_not_ethercat(self):
        result = classify(self.env, {}, [{"ok": False, "interface": "{nic}", "error": "No slaves"}])
        self.assertIsNone(result["selected"])
        self.assertEqual(result["status"], "no_device")

    def test_reuse_active_service(self):
        active = {"ok": True, "interface": "{nic}", "slave": 1}
        result = classify(self.env, {}, [], active)
        self.assertTrue(result["selected"]["service_running"])
        self.assertEqual(result["next_command"][-4:], ["state", "read", "Pos", "ErrorCode"])

    def test_mac_ethercat_requires_bpf_not_npcap(self):
        env = {"platform": "darwin", "python_bits": 64, "pysoem": True, "bpf_access": False,
               "wired": [{"InterfaceGuid": "en5"}]}
        needs = ethercat_requirements(env)
        self.assertEqual([n["component"] for n in needs], ["bpf_permissions"])
        env["bpf_access"] = True
        self.assertEqual(ethercat_requirements(env), [])

    def test_mac_wired_selection_excludes_wifi(self):
        listing = "Hardware Port: Wi-Fi\nDevice: en0\nEthernet Address: aa\n\nHardware Port: USB 10/100/1000 LAN\nDevice: en5\nEthernet Address: bb\n\nHardware Port: Thunderbolt Bridge\nDevice: bridge0\n"
        self.assertEqual(parse_macos_ports(listing), [{"Name": "USB 10/100/1000 LAN", "InterfaceGuid": "en5"}])

    def test_native_canopen_endpoint_keeps_backend(self):
        result = classify(self.env, {"probes": [{"transport": "canopen", "responding_ids": [7], "backend_args": ["--interface", "gs_usb", "--channel", "0"]}]}, [])
        self.assertEqual(result["next_command"][3:7], ["--interface", "gs_usb", "--channel", "0"])

    def test_serial_candidates_do_not_open_ports(self):
        with patch.object(zeroerr.sys, "platform", "darwin"), patch.dict(zeroerr.os.environ, {}, clear=True), \
                patch.object(zeroerr, "run_json", return_value={"adapters": [], "serial_ports": [{"device": "/dev/cu.sensor"}]}) as run:
            result = can_discovery(SimpleNamespace(can_interface=None, can_channel=None))
        self.assertTrue(result["setup_required"])
        self.assertEqual(run.call_count, 1)
        self.assertEqual(run.call_args.args[0][-1], "adapters")

    def test_explicit_slcan_channel_uses_canopen_only(self):
        with patch.object(zeroerr, "run_json", side_effect=lambda *a, **k: {"responding_ids": [1]}) as run:
            result = can_discovery(SimpleNamespace(can_interface="slcan", can_channel="/dev/cu.can0"))
        self.assertEqual(run.call_count, 1)
        self.assertEqual(result["probes"][0]["transport"], "canopen")
        self.assertEqual(result["probes"][0]["backend_args"], ["--interface", "slcan", "--channel", "/dev/cu.can0"])
        self.assertEqual(run.call_args.args[0][-1], "discover")

    def test_same_id_different_adapters_are_not_merged(self):
        probes = [{"transport": "canopen", "responding_ids": [3], "adapter_key": key}
                  for key in ("gs_usb:0", "gs_usb:1")]
        self.assertEqual(classify(self.env, {"probes": probes}, [])["status"], "select_device")

    def test_windows_scans_canopen_without_custom_can(self):
        def reply(command, **kw):
            if command[-1] == "adapters":
                return {"adapters": []}
            return {"responding_ids": [3]}
        with patch.object(zeroerr.sys, "platform", "win32"), patch.dict(zeroerr.os.environ, {}, clear=True), \
                patch.object(zeroerr, "run_json", side_effect=reply) as run:
            result = can_discovery(SimpleNamespace(can_interface=None, can_channel=None))
        self.assertEqual([p["transport"] for p in result["probes"]], ["canopen"])
        self.assertEqual(run.call_count, 2)
        self.assertIn("--device-index", result["probes"][0]["backend_args"])
        self.assertEqual(classify(self.env, result, [])["status"], "ready")

    def test_explicit_ecan_other_channel(self):
        with patch.object(zeroerr.sys, "platform", "win32"), \
                patch.object(zeroerr, "run_json", return_value={"responding_ids": [2]}) as run:
            result = can_discovery(SimpleNamespace(can_interface="ecan", can_channel="1"))
        self.assertEqual(run.call_count, 1)
        self.assertEqual(result["probes"][0]["backend_args"][:4], ["--interface", "ecan", "--channel", "1"])

    def test_dispatch_only_standard_protocols(self):
        self.assertEqual(set(zeroerr.ENTRIES), {"canopen", "ethercat"})
        for protocol in ("canopen", "ethercat"):
            with patch.object(zeroerr.subprocess, "call", return_value=0) as call, \
                    patch.object(zeroerr, "detect") as detect:
                self.assertEqual(zeroerr.main([protocol, "--help"]), 0)
                detect.assert_not_called()
                self.assertEqual(call.call_args.args[0][2], str(zeroerr.ENTRIES[protocol]))

    def test_ethercat_active_skips_discovery(self):
        active = {"ok": True, "interface": "{nic}", "slave": 1}
        with patch.object(zeroerr, "host_environment", return_value=self.env), \
                patch.object(zeroerr, "active_ethercat", return_value=active), \
                patch.object(zeroerr, "can_discovery", return_value={}), \
                patch.object(zeroerr, "run_json") as run:
            result = zeroerr.detect()
        run.assert_not_called()
        self.assertEqual(result["status"], "ready")

    def test_mac_environment_link_and_permission(self):
        listing = "Hardware Port: USB Ethernet\nDevice: en5\n\nHardware Port: Wi-Fi\nDevice: en0\n"
        with patch.object(zeroerr.subprocess, "run", side_effect=[SimpleNamespace(returncode=0, stdout=listing), SimpleNamespace(stdout="status: active")]), \
                patch.object(zeroerr.glob, "glob", return_value=[]), \
                patch.object(zeroerr.os, "geteuid", return_value=0, create=True), \
                patch.object(zeroerr.importlib.util, "find_spec", return_value=True):
            env = zeroerr.macos_environment()
        self.assertTrue(env["bpf_access"])
        self.assertEqual(env["wired"][0]["InterfaceGuid"], "en5")


if __name__ == "__main__":
    unittest.main()

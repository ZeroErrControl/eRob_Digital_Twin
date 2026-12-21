import sys
from pathlib import Path
import unittest
from unittest.mock import patch
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import zeroerr
from zeroerr import classify, ethercat_requirements, parse_macos_ports, can_discovery


class DetectTests(unittest.TestCase):
    def test_explicit_gcan_never_probes_ethercat_and_keeps_binding(self):
        flags = ["--interface", "gcan212", "--channel", "192.168.1.10:4001",
                 "--local-address", "192.168.1.20", "--interface-index", "16", "--gateway-channel", "1"]
        args = SimpleNamespace(can_interface="gcan212", can_channel="192.168.1.10:4001")
        found = {"scan_complete": True, "probes": [{"responding_ids": [3], "backend_args": flags}]}
        with patch.object(zeroerr, "can_discovery", return_value=found), \
                patch.object(zeroerr, "host_environment") as host, \
                patch.object(zeroerr, "active_ethercat") as ec:
            result = zeroerr.detect(args)
        self.assertEqual(result["status"], "read_only_ready")
        self.assertEqual(result["next_command"][3:], flags + ["--can-id", "3", "identity-state"])
        host.assert_not_called()
        ec.assert_not_called()

    def test_gcan_partial_scan_is_not_ready(self):
        args = SimpleNamespace(can_interface="gcan212", can_channel="192.168.1.10:4001")
        with patch.object(zeroerr, "can_discovery", return_value={"scan_complete": False,
                          "probes": [{"responding_ids": [3], "backend_args": []}]}):
            result = zeroerr.detect(args)
        self.assertFalse(result["ok"])
        self.assertIsNone(result["selected"])
        self.assertEqual(result["status"], "scan_incomplete")

    def test_gcan_options_forwarded_without_ethercat_or_usb_enumeration(self):
        args = SimpleNamespace(can_interface="gcan212", can_channel="192.168.1.10:4001",
                               can_local_address="192.168.1.20", can_interface_index=16,
                               can_gateway_channel=1, can_candidates="1-127")
        with patch.object(zeroerr, "run_json", return_value={"probes": []}) as run:
            can_discovery(args)
        self.assertEqual(run.call_count, 1)
        command = run.call_args.args[0]
        for flag, value in (("--local-address", "192.168.1.20"), ("--interface-index", "16"),
                            ("--gateway-channel", "1"), ("--candidates", "1-127")):
            self.assertEqual(command[command.index(flag) + 1], value)

    def setUp(self):
        self.env = {"platform": "win32", "python_bits": 64, "npcap": "Running",
                    "pcap_api": True, "pysoem": True, "wired": [{"InterfaceGuid": "{nic}"}]}
        self.ec = [{"ok": True, "interface": "{nic}", "slaves": [{"slave": 1, "name": "ZeroErr"}]}]

    def test_can(self):
        result = classify(self.env, {"responding_ids": [3]}, [])
        self.assertEqual(result["selected"]["transport"], "canopen")
        self.assertEqual(result["selected"]["can_id"], 3)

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

    def test_can_works_without_ethercat_dependencies(self):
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

    def test_mac_active_service_works_without_client_bpf_permission(self):
        env = {"platform": "darwin", "python_bits": 64, "pysoem": True, "bpf_access": False,
               "wired": [{"InterfaceGuid": "en5"}]}
        active = {"ok": True, "interface": "en5", "slave": 1}
        with patch.object(zeroerr, "host_environment", return_value=env), \
                patch.object(zeroerr, "active_ethercat", return_value=active), \
                patch.object(zeroerr, "can_discovery", return_value={}), \
                patch.object(zeroerr, "run_json") as run:
            result = zeroerr.detect()
        run.assert_not_called()
        self.assertEqual(result["status"], "ready")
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

    def test_native_can_endpoint_keeps_backend(self):
        result = classify(self.env, {"probes": [{"responding_ids": [7], "backend_args": ["--interface", "gs_usb", "--channel", "0"]}]}, [])
        self.assertEqual(result["next_command"][3:7], ["--interface", "gs_usb", "--channel", "0"])

    def test_serial_candidates_do_not_open_ports(self):
        with patch.object(zeroerr.sys, "platform", "darwin"), patch.dict(zeroerr.os.environ, {}, clear=True), \
                patch.object(zeroerr, "run_json", return_value={"adapters": [], "serial_ports": [{"device": "/dev/cu.sensor"}]}) as run:
            result = can_discovery(SimpleNamespace(can_interface=None, can_channel=None))
        self.assertTrue(result["setup_required"])
        self.assertEqual(run.call_count, 1)
        self.assertEqual(run.call_args.args[0][-1], "adapters")

    def test_explicit_slcan_channel(self):
        with patch.object(zeroerr, "run_json", return_value={"responding_ids": [1]}) as run:
            result = can_discovery(SimpleNamespace(can_interface="slcan", can_channel="/dev/cu.can0"))
        self.assertEqual(result["backend_args"], ["--interface", "slcan", "--channel", "/dev/cu.can0"])
        self.assertEqual(run.call_args.args[0][-1], "discover")

    def test_multichannel_discovery_keeps_exact_selected_backend(self):
        flags = ["--interface", "ecan", "--channel", "1", "--device-index", "2"]
        args = SimpleNamespace(can_interface="ecan", can_channel="0", can_channels="0,1",
                               can_device_indices="0,2", can_candidates="1-127", can_bitrate=1000000)
        with patch.object(zeroerr, "run_json", return_value={"probes": [
                {"responding_ids": [100], "backend_args": flags}]}) as run:
            can = zeroerr.can_discovery(args)
        command = run.call_args.args[0]
        self.assertEqual(command[command.index("--candidates") + 1], "1-127")
        self.assertEqual(command[command.index("--channels") + 1], "0,1")
        selected = classify(self.env, can, [])["selected"]
        self.assertEqual(selected["can_id"], 100)
        self.assertEqual(selected["backend_args"], flags)

    def test_mac_environment_link_and_permission(self):
        listing = "Hardware Port: USB Ethernet\nDevice: en5\n\nHardware Port: Wi-Fi\nDevice: en0\n"
        with patch.object(zeroerr.subprocess, "run", side_effect=[SimpleNamespace(returncode=0, stdout=listing), SimpleNamespace(stdout="status: active")]), \
                patch.object(zeroerr.glob, "glob", return_value=[]), \
                patch.object(zeroerr.os, "geteuid", return_value=0, create=True), \
                patch.object(zeroerr.importlib.util, "find_spec", return_value=True):
            env = zeroerr.macos_environment()
        self.assertTrue(env["bpf_access"])
        self.assertEqual(env["wired"][0]["InterfaceGuid"], "en5")

    # F4: Multi-slave EtherCAT service status only has the slaves list, not a top-level slave key.
    def test_active_multislave_service_lists_each_slave(self):
        active = {"ok": True, "interface": "en5", "slave_count": 2,
                  "slaves": [{"slave": 1}, {"slave": 2}]}
        result = classify(self.env, {}, [], active)
        self.assertEqual(result["status"], "select_device")
        self.assertIsNone(result["selected"])
        self.assertEqual([c["slave"] for c in result["candidates"]], [1, 2])
        for candidate in result["candidates"]:
            self.assertTrue(candidate["service_running"])
            self.assertEqual(candidate["command_prefix"][-4:],
                             ["--interface", "en5", "--slave", str(candidate["slave"])])

    def test_active_single_slave_status_with_list_is_one_candidate(self):
        active = {"ok": True, "interface": "en5", "slave_count": 1, "slave": 1, "slaves": [{"slave": 1}]}
        result = classify(self.env, {}, [], active)
        self.assertEqual(result["status"], "ready")
        self.assertEqual(len(result["candidates"]), 1)
        self.assertEqual(result["next_command"][-4:], ["state", "read", "Pos", "ErrorCode"])

    def test_detect_with_multislave_service_does_not_crash(self):
        active = {"ok": True, "interface": "en5", "slave_count": 2,
                  "slaves": [{"slave": 1}, {"slave": 2}]}
        with patch.object(zeroerr, "host_environment", return_value=self.env), \
                patch.object(zeroerr, "active_ethercat", return_value=active), \
                patch.object(zeroerr, "can_discovery", return_value={}), \
                patch.object(zeroerr, "run_json") as run, \
                patch.object(zeroerr, "emit") as out, \
                patch.dict(zeroerr.os.environ):
            zeroerr.os.environ.pop("ZEROERR_CAN_INTERFACE", None)
            code = zeroerr.main([])
        run.assert_not_called()
        self.assertEqual(code, 1)  # Two slaves require explicit selection, not an error exit
        result = out.call_args.args[0]
        self.assertNotIn("error", result)
        self.assertEqual(result["status"], "select_device")

    # F16: virtual offline simulation follows CAN-only discovery like gcan212.
    def test_virtual_never_probes_host_or_ethercat(self):
        flags = ["--interface", "virtual", "--channel", "1", "--bitrate", "1000000"]
        args = SimpleNamespace(can_interface="virtual", can_channel="1")
        found = {"scan_complete": True, "probes": [{"responding_ids": [1], "backend_args": flags}]}
        with patch.object(zeroerr, "can_discovery", return_value=found), \
                patch.object(zeroerr, "host_environment") as host, \
                patch.object(zeroerr, "active_ethercat") as ec, \
                patch.object(zeroerr, "run_json") as run:
            result = zeroerr.detect(args)
        host.assert_not_called()
        ec.assert_not_called()
        run.assert_not_called()
        self.assertTrue(result["ok"])
        self.assertTrue(result["simulated"])
        self.assertEqual(result["status"], "ready")
        self.assertEqual(result["ethercat_probes"], [])
        self.assertEqual(result["next_command"][3:],
                         flags + ["--can-id", "1", "state", "read", "ProductCode", "Statusword", "ErrorCode"])

    def test_virtual_empty_bus_is_no_device_not_ethercat_setup(self):
        args = SimpleNamespace(can_interface="virtual", can_channel="empty")
        with patch.object(zeroerr, "can_discovery", return_value={"scan_complete": True, "probes": [
                    {"responding_ids": [], "backend_args": []}]}), \
                patch.object(zeroerr, "host_environment") as host:
            result = zeroerr.detect(args)
        host.assert_not_called()
        self.assertFalse(result["ok"])
        self.assertTrue(result["simulated"])
        self.assertEqual(result["status"], "no_device")
        self.assertIn("simulated", result["message"].lower())

    def test_virtual_from_environment_variable_also_short_circuits(self):
        args = SimpleNamespace(can_interface=None, can_channel="1,2")
        found = {"scan_complete": True, "probes": [{"responding_ids": [1, 2], "backend_args": []}]}
        with patch.dict(zeroerr.os.environ, {"ZEROERR_CAN_INTERFACE": "virtual"}), \
                patch.object(zeroerr, "can_discovery", return_value=found), \
                patch.object(zeroerr, "host_environment") as host:
            result = zeroerr.detect(args)
        host.assert_not_called()
        self.assertEqual(result["status"], "select_device")
        self.assertTrue(result["simulated"])

    def test_gcan_result_keeps_read_only_without_simulated_marker(self):
        args = SimpleNamespace(can_interface="gcan212", can_channel="192.168.1.10:4001")
        with patch.object(zeroerr, "can_discovery", return_value={"scan_complete": True, "probes": [
                {"responding_ids": [], "backend_args": []}]}):
            result = zeroerr.detect(args)
        self.assertTrue(result["read_only"])
        self.assertNotIn("simulated", result)
        self.assertEqual(result["status"], "no_joint_response")

    # F17: Top-level help lists every entrypoint.
    def run_main(self, argv):
        import contextlib
        import io
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            try:
                code = zeroerr.main(argv)
            except SystemExit as exc:
                code = exc.code
        return code, buffer.getvalue()

    def test_top_level_help_lists_every_entry(self):
        code, text = self.run_main(["--help"])
        self.assertEqual(code, 0)
        for entry in ("detect", "canopen", "ethercat", "units", "gateway-check", "selfcheck", "virtual"):
            self.assertIn(entry, text)

    def test_gateway_check_and_selfcheck_have_their_own_help(self):
        code, text = self.run_main(["gateway-check", "--help"])
        self.assertEqual(code, 0)
        self.assertIn("--gateway", text)
        self.assertIn("--no-connect", text)
        code, text = self.run_main(["selfcheck", "--help"])
        self.assertEqual(code, 0)
        self.assertIn("--ethercat", text)


class NoAdapterMessageTests(unittest.TestCase):
    """R2-5: No-adapter hint matches current guidance (gateway-check -> next_command_text, --gcan-allow-control per command)."""

    def no_adapter_result(self):
        with patch.dict(zeroerr.os.environ, {}, clear=True), \
                patch.object(zeroerr, "run_json", return_value={"adapters": []}) as run:
            result = can_discovery(SimpleNamespace(can_interface=None, can_channel=None))
        self.assertEqual(run.call_count, 1)  # List adapters only; do not scan gateways or open ports
        self.assertTrue(result["setup_required"])
        return result["message"]

    def test_message_points_to_gateway_check_and_virtual(self):
        message = self.no_adapter_result()
        for expected in ("No USB-CAN/SLCAN/gs_usb adapter found",
                         "python scripts/zeroerr.py gateway-check --gateway <gateway-IP>",
                         "next_command_text", "read-only by default", "--gcan-allow-control",
                         "--can-interface virtual --can-channel 1"):
            with self.subTest(expected=expected):
                self.assertIn(expected, message)

    def test_message_drops_outdated_wording(self):
        message = self.no_adapter_result()
        for outdated in ("this round", "manually specify IP", "network gateway will not be scanned"):
            with self.subTest(outdated=outdated):
                self.assertNotIn(outdated, message)

    def test_suggested_offline_command_is_accepted_by_detect(self):
        # The suggested offline practice flags must be accepted directly: --can-interface virtual without --can-channel is rejected.
        args = SimpleNamespace(can_interface="virtual", can_channel="1")
        with patch.object(zeroerr, "run_json", return_value={"scan_complete": True, "responding_ids": [1]}) as run:
            result = can_discovery(args)
        self.assertNotIn("setup_required", result)
        self.assertEqual(run.call_args.args[0][-1], "discover")


if __name__ == "__main__":
    unittest.main()

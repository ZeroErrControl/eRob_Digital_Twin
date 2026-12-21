"""Offline tests for gateway-check / resolve_binding: all OS queries and gateway sockets are mocked except one real 127.0.0.1 loopback test."""
import contextlib
import io
import json
import socket
import struct
import sys
import threading
from pathlib import Path
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import netcheck
import zeroerr

# Sample PowerShell output matching the 2026-10-22 local read-only capture (Ethernet APIPA + Wi-Fi 192.168.1.142/22 overlapping factory IP).
WINDOWS_ADAPTERS = [
    {"name": "WLAN 3", "index": 20, "status": "Not Present", "media": "Native 802.11",
     "physical_media": "Native 802.11", "description": "Intel Wi-Fi", "virtual": False},
    {"name": "Ethernet", "index": 16, "status": "Up", "media": "802.3", "physical_media": "802.3",
     "description": "Intel(R) Ethernet Controller I226-V", "virtual": False},
    {"name": "vEthernet (WSL)", "index": 39, "status": "Up", "media": "802.3", "physical_media": "Unspecified",
     "description": "Hyper-V Virtual Ethernet Adapter", "virtual": True},
    {"name": "Bluetooth Network Connection", "index": 10, "status": "Disconnected", "media": "802.3", "physical_media": "BlueTooth",
     "description": "Bluetooth Device (Personal Area Network)", "virtual": True},
    {"name": "WLAN", "index": 9, "status": "Up", "media": "Native 802.11", "physical_media": "Native 802.11",
     "description": "Intel(R) Wi-Fi 7 BE200", "virtual": False},
]
WINDOWS_ADDRESSES = [
    {"index": 39, "alias": "vEthernet (WSL)", "address": "172.27.112.1", "prefix": 20, "state": "Preferred"},
    {"index": 11, "alias": "WLAN 5", "address": "169.254.112.166", "prefix": 16, "state": "Tentative"},
    {"index": 10, "alias": "Bluetooth Network Connection", "address": "169.254.50.46", "prefix": 16, "state": "Tentative"},
    {"index": 9, "alias": "WLAN", "address": "192.168.1.142", "prefix": 22, "state": "Preferred"},
    {"index": 16, "alias": "Ethernet", "address": "169.254.151.157", "prefix": 16, "state": "Preferred"},
    {"index": 1, "alias": "Loopback Pseudo-Interface 1", "address": "127.0.0.1", "prefix": 8, "state": "Preferred"},
]

MAC_PORTS = ("Hardware Port: Wi-Fi\nDevice: en0\nEthernet Address: aa\n\n"
             "Hardware Port: USB 10/100/1000 LAN\nDevice: en5\nEthernet Address: bb\n\n"
             "Hardware Port: Thunderbolt Bridge\nDevice: bridge0\nEthernet Address: cc\n")
MAC_IFCONFIG = """lo0: flags=8049<UP,LOOPBACK,RUNNING,MULTICAST> mtu 16384
\tinet 127.0.0.1 netmask 0xff000000
en0: flags=8863<UP,BROADCAST,SMART,RUNNING,SIMPLEX,MULTICAST> mtu 1500
\tether aa:aa:aa:aa:aa:aa
\tinet 192.168.1.142 netmask 0xfffffc00 broadcast 192.168.3.255
\tstatus: active
en5: flags=8863<UP,BROADCAST,SMART,RUNNING,SIMPLEX,MULTICAST> mtu 1500
\tether bb:bb:bb:bb:bb:bb
\tinet 169.254.33.7 netmask 0xffff0000 broadcast 169.254.255.255
\tstatus: active
bridge0: flags=8822<BROADCAST,SMART,SIMPLEX,MULTICAST> mtu 1500
\tstatus: inactive
utun3: flags=8051<UP,POINTOPOINT,RUNNING,MULTICAST> mtu 1380
"""
MAC_INDEX = {"en0": 14, "en5": 22, "lo0": 1, "bridge0": 30, "utun3": 31}
READ_ONLY_COMMANDS = ("powershell.exe", "/usr/sbin/networksetup", "/sbin/ifconfig", "/usr/sbin/sysctl")


class FakeHost:
    """Records every subprocess query and answers with canned, read-only output."""

    def __init__(self, adapters=None, addresses=None, ports=MAC_PORTS, ifconfig=MAC_IFCONFIG):
        self.adapters = WINDOWS_ADAPTERS if adapters is None else adapters
        self.addresses = WINDOWS_ADDRESSES if addresses is None else addresses
        self.ports, self.ifconfig = ports, ifconfig
        self.commands = []

    def __call__(self, command, timeout=15):
        self.commands.append(list(command))
        exe = command[0].replace("\\", "/").lower()
        if exe.endswith("powershell.exe"):
            script = command[-1]
            if "Get-NetAdapter" in script:
                return 0, "\n" + json.dumps({"adapters": self.adapters, "addresses": self.addresses},
                                            ensure_ascii=False) + "\n", ""
            if "Get-Service npcap" in script:
                return 0, "Running\n", ""
        if exe == "/usr/sbin/networksetup":
            return 0, self.ports, ""
        if exe == "/sbin/ifconfig":
            return 0, self.ifconfig, ""
        if exe == "/usr/sbin/sysctl":
            return 1, "", "unknown oid"
        raise AssertionError(f"unexpected command {command}")

    def assert_read_only(self, case):
        for command in self.commands:
            case.assertTrue(command[0].replace("\\", "/").lower().endswith(READ_ONLY_COMMANDS), command)
            text = " ".join(command)
            case.assertNotRegex(text, r"\b(Set|New|Remove|Disable|Enable|Restart|Rename|Start|Stop)-\w+")
            case.assertNotIn("netsh", text)
        for command in (c for c in self.commands if c[0].endswith("networksetup")):
            case.assertEqual(command[1:], ["-listallhardwareports"])
        for command in (c for c in self.commands if c[0].endswith("ifconfig")):
            case.assertEqual(command[1:], [])


def fake_socket():
    sock = MagicMock()
    factory = MagicMock(return_value=sock)
    return factory, sock


def on(platform_name, host):
    stack = contextlib.ExitStack()
    stack.enter_context(patch.object(netcheck, "current_platform", return_value=platform_name))
    stack.enter_context(patch.object(netcheck, "_run", side_effect=host))
    stack.enter_context(patch.object(netcheck.socket, "if_nametoindex", side_effect=lambda n: MAC_INDEX[n],
                                     create=True))
    return stack


def adapter(name, index, status="Up", physical="802.3", virtual=False):
    return {"name": name, "index": index, "status": status, "media": "802.3", "physical_media": physical,
            "description": name, "virtual": virtual}


def address(index, value, prefix=16, state="Preferred"):
    return {"index": index, "alias": str(index), "address": value, "prefix": prefix, "state": state}


class ResolveBindingWindowsTests(unittest.TestCase):
    def test_link_local_gateway_picks_the_wired_apipa_address(self):
        host = FakeHost()
        with on("win32", host):
            binding = netcheck.resolve_binding("169.254.212.10")
        self.assertEqual(binding["local_address"], "169.254.151.157")
        self.assertEqual(binding["interface_index"], 16)
        self.assertEqual(binding["interface_name"], "Ethernet")
        self.assertEqual(binding["method"], "auto_link_local")
        self.assertEqual(len(binding["candidates"]), 1)
        host.assert_read_only(self)

    def test_accepts_ip_with_port(self):
        with on("win32", FakeHost()):
            self.assertEqual(netcheck.resolve_binding("169.254.212.10:4002")["interface_index"], 16)

    def test_factory_address_covered_only_by_wifi_is_refused_and_names_the_conflict(self):
        with on("win32", FakeHost()):
            with self.assertRaises(ValueError) as caught:
                netcheck.resolve_binding("192.168.1.10")
        message = str(caught.exception)
        self.assertIn("WLAN", message)
        self.assertIn("192.168.1.142/22", message)
        self.assertIn("gateway-check", message)
        self.assertIn("No address on any active wired adapter matches gateway 192.168.1.10's subnet", message)

    def test_wired_static_address_wins_and_wifi_overlap_is_warned(self):
        addresses = [a for a in WINDOWS_ADDRESSES if a["index"] != 16] + [address(16, "192.168.1.20", 24)]
        with on("win32", FakeHost(addresses=addresses)):
            binding = netcheck.resolve_binding("192.168.1.10")
        self.assertEqual((binding["local_address"], binding["interface_index"]), ("192.168.1.20", 16))
        self.assertEqual(binding["method"], "auto_same_subnet")
        self.assertEqual([o["interface_name"] for o in binding["other_covering"]], ["WLAN"])
        self.assertTrue(any("WLAN" in w for w in binding["warnings"]))

    def test_two_wired_matches_are_ambiguous(self):
        adapters = WINDOWS_ADAPTERS + [adapter("Ethernet 2", 23)]
        addresses = WINDOWS_ADDRESSES + [address(23, "169.254.9.9")]
        with on("win32", FakeHost(adapters=adapters, addresses=addresses)):
            with self.assertRaises(ValueError) as caught:
                netcheck.resolve_binding("169.254.212.10")
        self.assertIn("2 wired addresses", str(caught.exception))

    def test_virtual_and_bluetooth_link_local_are_never_selected(self):
        adapters = [adapter("vEthernet", 39, physical="Unspecified", virtual=True),
                    adapter("Bluetooth", 10, physical="BlueTooth", virtual=True), adapter("Ethernet", 16, "Disconnected")]
        addresses = [address(39, "169.254.1.1"), address(10, "169.254.2.2"), address(16, "169.254.3.3")]
        with on("win32", FakeHost(adapters=adapters, addresses=addresses)):
            with self.assertRaises(ValueError) as caught:
                netcheck.resolve_binding("169.254.212.10")
            report = netcheck.check("169.254.212.10", connect=False)
        self.assertIn("No active wired Ethernet link", str(caught.exception))
        self.assertEqual(report["status"], "no_wired_link")
        self.assertEqual(report["wired_matches"], [])

    def test_tentative_apipa_is_not_usable_yet(self):
        addresses = [address(16, "169.254.151.157", state="Tentative")]
        with on("win32", FakeHost(addresses=addresses)):
            report = netcheck.check("169.254.212.10", connect=False)
        self.assertEqual(report["status"], "no_matching_address")
        self.assertEqual(report["pending_addresses"][0]["state"], "Tentative")
        self.assertIn("1 minute", report["message"])

    def test_numeric_address_state_and_single_object_json_are_accepted(self):
        data = {"adapters": adapter("Ethernet", 16), "addresses": address(16, "169.254.7.7", state="4")}
        rows = netcheck.windows_interfaces(data)
        self.assertEqual(rows[0]["addresses"][0]["usable"], True)

    def test_local_address_equal_to_gateway_is_a_conflict(self):
        addresses = [address(16, "169.254.212.10")]
        with on("win32", FakeHost(addresses=addresses)):
            report = netcheck.check("169.254.212.10", connect=False)
        self.assertEqual(report["status"], "no_matching_address")
        self.assertTrue(any("conflicts with the gateway" in w for w in report["warnings"]))

    def test_inventory_failure_is_a_value_error_for_auto_binding(self):
        with on("win32", lambda command, timeout=15: (1, "", "Access denied")):
            with self.assertRaises(ValueError) as caught:
                netcheck.resolve_binding("169.254.212.10")
        self.assertIn("--interface-index", str(caught.exception))

    def test_unsupported_platform(self):
        with on("linux", FakeHost()):
            with self.assertRaises(ValueError):
                netcheck.resolve_binding("169.254.212.10")
            report = netcheck.check("169.254.212.10")
        self.assertEqual(report["status"], "environment_error")
        self.assertFalse(report["ok"])

    def test_invalid_gateway(self):
        for value in ("abc", "0.0.0.0", "224.0.0.1", "127.0.0.1", "169.254.212.10:0", "169.254.212.10:x"):
            with self.assertRaises(ValueError):
                netcheck.parse_gateway(value)


class ResolveBindingMacTests(unittest.TestCase):
    def test_mac_link_local_on_usb_lan(self):
        host = FakeHost()
        with on("darwin", host):
            binding = netcheck.resolve_binding("169.254.212.10")
        self.assertEqual(binding["local_address"], "169.254.33.7")
        self.assertEqual(binding["interface_index"], 22)
        self.assertEqual(binding["interface_name"], "USB 10/100/1000 LAN")
        host.assert_read_only(self)

    def test_mac_factory_address_only_wifi_covers(self):
        with on("darwin", FakeHost()):
            report = netcheck.check("192.168.1.10", connect=False)
        self.assertEqual(report["status"], "no_matching_address")
        self.assertTrue(report["other_interface_covers_gateway"])
        self.assertEqual(report["other_covering"][0]["device"], "en0")
        self.assertEqual(report["setup_guide"]["address_plan"], "static")
        mac = " ".join(c["command"] for c in report["setup_guide"]["macos"]["commands"])
        self.assertIn("sudo ifconfig en5 alias 192.168.1.20 netmask 255.255.255.0", mac)
        self.assertIn("Local Network", report["notes"][0])

    def test_mac_inactive_cable_is_no_wired_link(self):
        listing = MAC_IFCONFIG.replace("inet 169.254.33.7 netmask 0xffff0000 broadcast 169.254.255.255\n\tstatus: active",
                                       "status: inactive")
        with on("darwin", FakeHost(ifconfig=listing)):
            report = netcheck.check("169.254.212.10", connect=False)
        self.assertEqual(report["status"], "no_wired_link")
        self.assertIn("macos", report["setup_guide"])

    def test_netmask_parsing(self):
        self.assertEqual(netcheck.prefix_from_netmask("0xffff0000"), 16)
        self.assertEqual(netcheck.prefix_from_netmask("0xfffffc00"), 22)
        self.assertEqual(netcheck.prefix_from_netmask("255.255.255.0"), 24)


class GatewayCheckTests(unittest.TestCase):
    def test_ready_connects_on_bound_nic_without_sending_and_gives_probe_command(self):
        factory, sock = fake_socket()
        with on("win32", FakeHost()), patch.object(netcheck.socket, "socket", factory):
            report = netcheck.check("169.254.212.10", gateway_channel=1)
        self.assertEqual(report["status"], "ready")
        self.assertTrue(report["ok"])
        sock.setsockopt.assert_called_once_with(socket.IPPROTO_IP, 31, struct.pack("!I", 16))
        sock.bind.assert_called_once_with(("169.254.151.157", 0))
        sock.connect.assert_called_once_with(("169.254.212.10", 4001))
        sock.send.assert_not_called()
        sock.sendall.assert_not_called()
        sock.close.assert_called_once()
        self.assertFalse(report["tcp_check"]["data_sent"])
        command = report["next_command"]
        # Updated expectation (2026-10-22 cleanroom-3.11): script path is absolute so it works from any cwd.
        self.assertEqual(command[1:], [str(netcheck.ROOT / "scripts" / "zeroerr.py"), "canopen", "--interface", "gcan212",
                                       "--channel", "169.254.212.10:4001", "--local-address", "169.254.151.157",
                                       "--interface-index", "16", "--gateway-channel", "1", "gateway-probe"])
        self.assertIn("gateway-probe", report["next_command_text"])
        self.assertNotIn("setup_guide", report)
        self.assertFalse(report["changes_made"])

    def test_mac_binds_with_ip_bound_if(self):
        factory, sock = fake_socket()
        with on("darwin", FakeHost()), patch.object(netcheck.socket, "socket", factory):
            report = netcheck.check("169.254.212.10:4002", gateway_channel=2)
        sock.setsockopt.assert_called_once_with(socket.IPPROTO_IP, 25, 22)
        sock.connect.assert_called_once_with(("169.254.212.10", 4002))
        self.assertEqual(report["next_command"][-3:], ["--gateway-channel", "2", "gateway-probe"])

    def test_refused_connection_is_unreachable_with_guides_for_both_systems(self):
        factory, sock = fake_socket()
        sock.connect.side_effect = ConnectionRefusedError(10061, "refused")
        with on("win32", FakeHost()), patch.object(netcheck.socket, "socket", factory):
            report = netcheck.check("169.254.212.10")
        self.assertEqual(report["status"], "unreachable")
        self.assertFalse(report["ok"])
        self.assertIn("4001", report["tcp_check"]["hint"])
        self.assertTrue(report["setup_guide"]["windows"]["steps"])
        self.assertTrue(report["setup_guide"]["macos"]["steps"])
        self.assertIn("gateway-check", report["next_command"])
        sock.close.assert_called_once()

    def test_timeout_hint(self):
        factory, sock = fake_socket()
        sock.connect.side_effect = socket.timeout("timed out")
        with on("win32", FakeHost()), patch.object(netcheck.socket, "socket", factory):
            report = netcheck.check("169.254.212.10", timeout=0.5)
        self.assertEqual(report["status"], "unreachable")
        self.assertIn("timed out", report["tcp_check"]["hint"])
        sock.settimeout.assert_called_once_with(0.5)

    def test_no_connect_never_opens_a_socket(self):
        with on("win32", FakeHost()), patch.object(netcheck.socket, "socket") as factory:
            report = netcheck.check("169.254.212.10", connect=False)
        factory.assert_not_called()
        self.assertEqual(report["status"], "ready")
        self.assertFalse(report["tcp_check"]["attempted"])

    def test_no_socket_when_no_binding(self):
        with on("win32", FakeHost()), patch.object(netcheck.socket, "socket") as factory:
            report = netcheck.check("192.168.1.10")
        factory.assert_not_called()
        self.assertEqual(report["status"], "no_matching_address")
        guide = report["setup_guide"]
        windows = " ".join(c["command"] for c in guide["windows"]["commands"])
        self.assertIn('name="Ethernet" source=static address=192.168.1.20 mask=255.255.255.0', windows)
        self.assertIn("source=dhcp", windows)
        self.assertIn(netcheck.PLANNED_GATEWAY, guide["long_term"])
        self.assertTrue(all("confirm" in c["requires"].lower() for c in guide["windows"]["commands"]))

    def test_link_local_plan_guide_turns_on_dhcp(self):
        adapters = [adapter("Ethernet", 16)]
        addresses = [address(16, "10.0.0.5", 24)]
        with on("win32", FakeHost(adapters=adapters, addresses=addresses)):
            report = netcheck.check("169.254.212.10")
        guide = report["setup_guide"]
        self.assertEqual(guide["address_plan"], "link_local")
        self.assertIn("source=dhcp", guide["windows"]["commands"][0]["command"])
        self.assertIn("-setdhcp", guide["macos"]["commands"][0]["command"])

    def test_ambiguous_lists_each_candidate_command_and_no_next(self):
        adapters = WINDOWS_ADAPTERS + [adapter("Ethernet 2", 23)]
        addresses = WINDOWS_ADDRESSES + [address(23, "169.254.9.9")]
        with on("win32", FakeHost(adapters=adapters, addresses=addresses)), \
                patch.object(netcheck.socket, "socket") as factory:
            report = netcheck.check("169.254.212.10")
        factory.assert_not_called()
        self.assertEqual(report["status"], "ambiguous")
        self.assertIsNone(report["next_command"])
        self.assertEqual(sorted(m["interface_index"] for m in report["wired_matches"]), [16, 23])
        self.assertTrue(all("gateway-probe" in m["command"] for m in report["wired_matches"]))

    def test_example_static_address_skips_used_ones(self):
        rows = [{"addresses": [{"address": "192.168.1.20"}]}]
        self.assertEqual(netcheck.example_static_address(netcheck.parse_gateway("192.168.1.10")[0], rows),
                         "192.168.1.21")

    def test_windows_command_text_quotes_paths_with_spaces(self):
        text = netcheck.command_text([r"C:\Program Files\Python\python.exe", "scripts/zeroerr.py", "detect"], "win32")
        self.assertTrue(text.startswith('& "C:\\Program Files'))
        self.assertEqual(netcheck.command_text(["/a b/python", "x"], "darwin"), "'/a b/python' x")

    def test_loopback_connect_sends_no_data(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(5)
        received = []

        def accept():
            conn, _ = server.accept()
            with conn:
                conn.settimeout(5)
                received.append(conn.recv(64))

        worker = threading.Thread(target=accept)
        worker.start()
        try:
            result = netcheck.tcp_check("127.0.0.1", server.getsockname()[1], "127.0.0.1", 1, "loopback-test", 2)
            worker.join(5)
        finally:
            server.close()
        self.assertTrue(result["connected"])
        self.assertEqual(received, [b""])  # Peer only observes connection close with zero bytes received


class EntryTests(unittest.TestCase):
    def run_main(self, argv):
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            try:
                code = zeroerr.main(argv)
            except SystemExit as exc:
                code = exc.code
        return code, buffer.getvalue()

    def test_gateway_check_entry_prints_json(self):
        with on("win32", FakeHost()):
            code, text = self.run_main(["gateway-check", "--gateway", "169.254.212.10", "--no-connect"])
        self.assertEqual(code, 0)
        report = json.loads(text)
        self.assertEqual(report["status"], "ready")
        self.assertEqual(report["selected"]["interface_index"], 16)
        for key in ("system", "wired_interfaces", "wired_matches", "other_interface_covers_gateway",
                    "selected", "tcp_check", "next_command", "next_command_text"):
            self.assertIn(key, report)

    def test_gateway_check_failure_exit_code(self):
        with on("win32", FakeHost()):
            code, text = self.run_main(["gateway-check", "--gateway", "192.168.1.10", "--no-connect"])
        self.assertEqual(code, 1)
        self.assertEqual(json.loads(text)["status"], "no_matching_address")

    def test_bad_gateway_is_rejected_by_parser(self):
        with contextlib.redirect_stderr(io.StringIO()):
            code, _ = self.run_main(["gateway-check", "--gateway", "not-an-ip"])
        self.assertEqual(code, 2)


if __name__ == "__main__":
    unittest.main()

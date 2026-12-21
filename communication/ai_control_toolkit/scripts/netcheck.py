"""GCAN-212 direct-link check (gateway-check): read-only check of whether a local
wired NIC can reach the gateway directly.

GCAN-212 is an Ethernet-to-CAN gateway. When a computer connects directly without
DHCP, the wired Ethernet port automatically obtains a 169.254.x.x link-local
address (Windows APIPA / macOS self-assigned IP). When the gateway is preconfigured
to 169.254.212.10/16, any directly attached host shares the subnet without changing
host settings. When the gateway is still at its factory IP (192.168.1.10), the host
needs a temporary static IP that must be confirmed and applied by the user; this
module only outputs guidance and command examples and never modifies system settings.

All OS queries are read-only: Windows uses Get-NetAdapter / Get-NetIPAddress, and
macOS uses networksetup -listallhardwareports and ifconfig. The TCP connectivity
check opens a socket bound to the selected wired NIC and closes it immediately
without sending any payload; --no-connect skips it.

The public helper resolve_binding(gateway_ip) is called by CANopen's
--local-address auto option and preserves its signature.
"""
from __future__ import annotations

import argparse
import errno
import ipaddress
import json
import os
import platform
import re
import shlex
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PORT = 4001  # GCAN-212 factory default: CAN1 port 4001 (CAN2 is 4002), see references/gcan212.md
PLANNED_GATEWAY = "169.254.212.10"  # Project preconfigured gateway IP (mask 255.255.0.0); verify actual gateway config
FACTORY_GATEWAY = "192.168.1.10"  # GCAN-212 factory default IP
EXAMPLE_HOST_NUMBER = 20  # 192.168.1.20 used in 2026-10-20 direct-link bench test; example host octet only
LINK_LOCAL = ipaddress.IPv4Network("169.254.0.0/16")
CONNECT_TIMEOUT = 3.0
STATUSES = ("ready", "no_wired_link", "no_matching_address", "ambiguous", "unreachable")
NO_CHANGES = "This tool is read-only and never modifies system or network settings; confirm and run any commands below manually."

WINDOWS_QUERY = r"""
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$ErrorActionPreference = 'Stop'
$adapters = @(Get-NetAdapter -ErrorAction SilentlyContinue | ForEach-Object {
    [pscustomobject]@{
        name = [string]$_.Name; index = [int]$_.InterfaceIndex; status = [string]$_.Status
        media = [string]$_.MediaType; physical_media = [string]$_.PhysicalMediaType
        description = [string]$_.InterfaceDescription; virtual = [bool]$_.Virtual
    }
})
$addresses = @(Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue | ForEach-Object {
    [pscustomobject]@{
        index = [int]$_.InterfaceIndex; alias = [string]$_.InterfaceAlias; address = [string]$_.IPAddress
        prefix = [int]$_.PrefixLength; state = [string]$_.AddressState
    }
})
[pscustomobject]@{ adapters = $adapters; addresses = $addresses } | ConvertTo-Json -Compress -Depth 4
"""


def current_platform():
    return sys.platform


def _run(command, timeout=15):
    """Run one read-only query; returns (returncode, stdout, stderr)."""
    try:
        done = subprocess.run(command, capture_output=True, encoding="utf-8", errors="replace",
                              timeout=timeout, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f"Query timed out ({timeout} s): {command[0]}") from exc
    except OSError as exc:
        raise RuntimeError(f"Failed to run {command[0]}: {exc}") from exc
    return done.returncode, done.stdout or "", done.stderr or ""


# ---------------------------------------------------------------- addresses
def unicast(value):
    address = ipaddress.IPv4Address(str(value).strip())
    if (address.is_multicast or address.is_unspecified or address.is_loopback
            or int(address) == 0xFFFFFFFF):
        raise ValueError(f"Gateway address {value} is not a directly reachable unicast IPv4 address")
    return address


def parse_gateway(value):
    """'IP' or 'IP:port' -> (IPv4Address, port); port defaults to CAN1's 4001."""
    text = str(value).strip()
    host, sep, port = text.rpartition(":")
    if not sep:
        host, port = text, str(DEFAULT_PORT)
    if not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError(f"Gateway format must be IPv4[:port], e.g. {PLANNED_GATEWAY} or {FACTORY_GATEWAY}:4001")
    try:
        return unicast(host), int(port)
    except ipaddress.AddressValueError as exc:
        raise ValueError(f"Gateway format must be IPv4[:port], e.g. {PLANNED_GATEWAY} or {FACTORY_GATEWAY}:4001") from exc


def prefix_from_netmask(text):
    value = int(text, 16) if text.lower().startswith("0x") else int(ipaddress.IPv4Address(text))
    return bin(value).count("1")


def match_kind(address, prefix, gateway):
    """'link_local' / 'subnet' when this local address reaches the gateway on-link, else None."""
    local = ipaddress.IPv4Address(address)
    if local in LINK_LOCAL and gateway in LINK_LOCAL:
        return "link_local"
    if prefix and 0 < int(prefix) <= 32 and gateway in ipaddress.IPv4Network(f"{local}/{int(prefix)}", strict=False):
        return "subnet"
    return None


def as_list(value):
    if value is None:
        return []
    return value if isinstance(value, list) else [value]


# ---------------------------------------------------------------- inventory
def windows_interfaces(data):
    """Normalize the PowerShell JSON (adapters + IPv4 addresses) into interface rows."""
    rows, by_index = [], {}
    for item in as_list(data.get("adapters")):
        physical = str(item.get("physical_media") or "")
        media = str(item.get("media") or "")
        if physical == "802.3" and not item.get("virtual"):
            kind = "wired"
        elif "802.11" in physical or "802.11" in media:
            kind = "wifi"
        else:
            kind = "other"
        status = str(item.get("status") or "")
        row = {"name": item.get("name"), "index": item.get("index"), "kind": kind, "status": status,
               "enabled": status not in ("Disabled", "Not Present"), "link_up": status == "Up",
               "description": item.get("description"), "addresses": []}
        rows.append(row)
        by_index[row["index"]] = row
    for item in as_list(data.get("addresses")):
        try:
            address = ipaddress.IPv4Address(str(item.get("address")))
        except ipaddress.AddressValueError:
            continue
        if address.is_loopback:
            continue
        row = by_index.get(item.get("index"))
        if row is None:
            row = {"name": item.get("alias"), "index": item.get("index"), "kind": "other", "status": "",
                   "enabled": True, "link_up": True, "description": None, "addresses": []}
            rows.append(row)
            by_index[row["index"]] = row
        state = str(item.get("state") or "")
        row["addresses"].append({"address": str(address), "prefix": int(item.get("prefix") or 0),
                                 "state": state, "usable": state.lower() in ("preferred", "4")})
    return rows


def windows_inventory():
    exe = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32", "WindowsPowerShell",
                       "v1.0", "powershell.exe")
    code, out, err = _run([exe, "-NoProfile", "-NonInteractive", "-Command", WINDOWS_QUERY])
    if code:
        raise RuntimeError((err or out).strip() or f"PowerShell exit code {code}")
    for line in reversed(out.splitlines()):
        try:
            return windows_interfaces(json.loads(line))
        except (json.JSONDecodeError, AttributeError):
            continue
    raise RuntimeError("PowerShell did not return a network adapter list")


def parse_hardware_ports(text):
    ports = []
    for block in re.split(r"\n\s*\n", text):
        label = re.search(r"^Hardware Port:\s*(.+?)\s*$", block, re.M)
        device = re.search(r"^Device:\s*(\S+)\s*$", block, re.M)
        if label and device:
            name = label[1]
            if re.search(r"wi-?fi|airport", name, re.I):
                kind = "wifi"
            elif re.search(r"bluetooth|bridge", name, re.I):
                kind = "other"
            else:
                kind = "wired"
            ports.append({"name": name, "device": device[1], "kind": kind})
    return ports


def parse_ifconfig(text):
    blocks = {}
    current = None
    for line in text.splitlines():
        head = re.match(r"^([A-Za-z0-9.]+):\s+flags=\w+<([^>]*)>", line)
        if head:
            current = {"flags": head[2].split(","), "status": None, "addresses": []}
            blocks[head[1]] = current
            continue
        if current is None:
            continue
        inet = re.match(r"^\s+inet\s+(\d+\.\d+\.\d+\.\d+)\s+netmask\s+(0x[0-9a-fA-F]+|\d+\.\d+\.\d+\.\d+)", line)
        if inet:
            current["addresses"].append({"address": inet[1], "prefix": prefix_from_netmask(inet[2]),
                                         "state": "", "usable": True})
            continue
        status = re.match(r"^\s+status:\s*(\S+)", line)
        if status:
            current["status"] = status[1]
    return blocks


def macos_interfaces(ports_text, ifconfig_text, nametoindex=None):
    nametoindex = nametoindex or socket.if_nametoindex
    ports = {port["device"]: port for port in parse_hardware_ports(ports_text)}
    rows = []
    for device, block in parse_ifconfig(ifconfig_text).items():
        port = ports.get(device)
        addresses = [a for a in block["addresses"] if not ipaddress.IPv4Address(a["address"]).is_loopback]
        if port is None and not addresses:
            continue
        try:
            index = nametoindex(device)
        except OSError:
            index = None
        up = "UP" in block["flags"]
        status = block["status"] or ("up" if up else "down")
        rows.append({"name": port["name"] if port else device, "device": device, "index": index,
                     "kind": port["kind"] if port else "other", "status": status, "enabled": up,
                     "link_up": up and (block["status"] == "active" if block["status"] else "RUNNING" in block["flags"]),
                     "description": None, "addresses": addresses})
    return rows


def macos_inventory():
    code, ports, err = _run(["/usr/sbin/networksetup", "-listallhardwareports"], 10)
    if code:
        raise RuntimeError(err.strip() or "Failed to list hardware ports (networksetup)")
    code, listing, err = _run(["/sbin/ifconfig"], 10)
    if code:
        raise RuntimeError(err.strip() or "Failed to read interface addresses (ifconfig)")
    return macos_interfaces(ports, listing)


def list_interfaces(platform_name=None):
    platform_name = platform_name or current_platform()
    if platform_name == "win32":
        return windows_inventory()
    if platform_name == "darwin":
        return macos_inventory()
    raise RuntimeError("Network adapter checks in this version only support Windows and macOS")


# ---------------------------------------------------------------- analysis
def public_row(row):
    keys = ("name", "device", "index", "status", "enabled", "link_up", "description")
    return {**{k: row.get(k) for k in keys if k in row},
            "addresses": [{"address": a["address"], "prefix": a["prefix"], "state": a["state"] or None,
                           "usable": a["usable"]} for a in row["addresses"]]}


def analyze(gateway, interfaces):
    """Pure decision: which wired address can reach the gateway on-link."""
    gateway = ipaddress.IPv4Address(str(gateway))
    wired = [row for row in interfaces if row["kind"] == "wired"]
    enabled = [row for row in wired if row["enabled"]]
    linked = [row for row in enabled if row["link_up"]]
    matches, others, warnings, pending = [], [], [], []
    for row in interfaces:
        for entry in row["addresses"]:
            if ipaddress.IPv4Address(entry["address"]) == gateway:
                warnings.append(f"Adapter '{row['name']}' has address {gateway}, which conflicts with the gateway; skipped")
                continue
            kind = match_kind(entry["address"], entry["prefix"], gateway)
            if not kind:
                continue
            item = {"interface_name": row["name"], "interface_index": row["index"],
                    "local_address": entry["address"], "prefix": entry["prefix"], "match": kind}
            if row.get("device"):
                item["device"] = row["device"]
            if row["kind"] != "wired":
                if entry["usable"] and row["link_up"]:
                    others.append({**item, "kind": row["kind"]})
            elif not row["link_up"]:
                continue
            elif not entry["usable"]:
                pending.append({**item, "state": entry["state"]})
            elif row["index"] is None:
                warnings.append(f"Wired adapter '{row['name']}' has no interface index and cannot bind the socket; skipped")
            else:
                matches.append(item)
    for item in others:
        label = "Wi-Fi" if item["kind"] == "wifi" else "Other adapter"
        warnings.append(f"{label} '{item['interface_name']}' ({item['local_address']}/{item['prefix']}) also covers "
                        f"gateway {gateway}: only a wired adapter will be selected and bound; without interface "
                        "binding the OS could route traffic to another device on that interface")
    result = {"wired_interfaces": [public_row(row) for row in wired], "wired_matches": matches,
              "pending_addresses": pending, "other_covering": others, "warnings": warnings}
    disabled = [row["name"] for row in wired if not row["enabled"]]
    if not linked:
        message = "No active wired Ethernet link: verify the Ethernet cable connects the host directly to GCAN-212 and the gateway is powered on"
        if disabled:
            message += f"; wired adapter(s) {', '.join(map(str, disabled))} are disabled or not present"
        if not wired:
            message = "No wired Ethernet adapter detected: on laptops, attach a USB/Thunderbolt Ethernet adapter and re-check"
        result.update(status="no_wired_link", message=message)
    elif len(matches) > 1:
        result.update(status="ambiguous",
                      message=f"{len(matches)} wired addresses share a subnet with gateway {gateway}; "
                              "will not auto-select. Disconnect unused wired adapters or pick one from wired_matches")
    elif matches:
        result.update(status="ready", message="Found a single wired address on the gateway subnet")
    else:
        message = f"No address on any active wired adapter matches gateway {gateway}'s subnet"
        if pending:
            message += "; an address is still being assigned (not Preferred), retry in about 1 minute"
        if others:
            message += "; Wi-Fi or another non-wired adapter covers this address and will not be selected"
        result.update(status="no_matching_address", message=message)
    return result


# ---------------------------------------------------------------- tcp
def connect_hint(exc, platform_name):
    code = getattr(exc, "errno", None)
    if isinstance(exc, ConnectionRefusedError) or code in (errno.ECONNREFUSED, 10061):
        return ("Connection refused by gateway: verify port (CAN1 default 4001, CAN2 default 4002) and TCP Server mode; "
                "each gateway channel accepts only one TCP client, so close other tools using it (such as the vendor config utility)")
    if isinstance(exc, (socket.timeout, TimeoutError)) or code in (errno.ETIMEDOUT, 10060):
        return "Connection timed out: verify gateway power, Ethernet cable, and actual gateway IP (check with the vendor config utility)"
    if code in (errno.ENETUNREACH, 10051):
        return "Network unreachable: the selected wired adapter has no route to the gateway; configure host IP per setup_guide"
    if code in (errno.EHOSTUNREACH, 10065):
        hint = "Host unreachable: the gateway did not answer ARP; verify gateway IP, power, and Ethernet cable"
        if platform_name == "darwin":
            hint += "; on macOS this can also happen if Local Network permission was denied (System Settings -> Privacy & Security -> Local Network)"
        return hint
    if code in (errno.EADDRNOTAVAIL, 10049):
        return "Local address is no longer present on that adapter (address changed); re-run the check"
    return "Connection failed: verify gateway IP, port, power, and Ethernet cable"


def tcp_check(host, port, local_address, interface_index, platform_name=None, timeout=CONNECT_TIMEOUT):
    """Open a TCP connection on the chosen NIC and close it at once; never sends data."""
    platform_name = platform_name or current_platform()
    result = {"attempted": True, "connected": False, "data_sent": False, "target": f"{host}:{port}",
              "local_address": local_address, "interface_index": interface_index, "timeout_s": timeout}
    started = time.perf_counter()
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        if platform_name == "win32":
            # IP_UNICAST_IF (31): Windows expects the interface index as a network-byte-order DWORD.
            sock.setsockopt(socket.IPPROTO_IP, 31, struct.pack("!I", interface_index))
        elif platform_name == "darwin":
            # IP_BOUND_IF (25) from Apple's netinet/in.h; native integer interface index.
            sock.setsockopt(socket.IPPROTO_IP, 25, interface_index)
        sock.bind((str(local_address), 0))
        sock.settimeout(timeout)
        sock.connect((str(host), int(port)))
        result["connected"] = True
    except OSError as exc:
        result.update(error=f"{type(exc).__name__}: {exc}", errno=getattr(exc, "errno", None),
                      hint=connect_hint(exc, platform_name))
    finally:
        sock.close()
        result["elapsed_ms"] = round((time.perf_counter() - started) * 1000)
    return result


# ---------------------------------------------------------------- commands and guides
def tool_command(*args):
    """Absolute interpreter and script path: the command works from any working directory."""
    return [sys.executable, str(ROOT / "scripts" / "zeroerr.py"), *map(str, args)]


PLAIN_ARG = r"[\w\-./:\\,=@+]+"


def command_text(command, platform_name=None):
    """One line to paste: POSIX shell on macOS/Linux; on Windows always the PowerShell form (call operator "& "
    in front, also without spaces, so the field has one format). cmd users take command_text_cmd()."""
    platform_name = platform_name or current_platform()
    if platform_name != "win32":
        return shlex.join(command)

    def quote(arg):
        return arg if re.fullmatch(PLAIN_ARG, arg) else '"' + arg.replace('"', '`"') + '"'

    return "& " + " ".join(quote(str(arg)) for arg in command)


def command_text_cmd(command):
    """The same command for cmd.exe (no call operator; arguments with spaces in double quotes)."""
    def quote(arg):
        return arg if re.fullmatch(PLAIN_ARG, arg) else '"' + arg.replace('"', '""') + '"'

    return " ".join(quote(str(arg)) for arg in command)


def add_command_texts(report, key, platform_name):
    """report[key] (argv list) -> key_text (shell line) and, on Windows, key_text_cmd as well."""
    command = report.get(key)
    report[f"{key}_text"] = command_text(command, platform_name) if command else None
    if platform_name == "win32":
        report[f"{key}_text_cmd"] = command_text_cmd(command) if command else None
    return report


def probe_command(host, port, binding, gateway_channel=1):
    return tool_command("canopen", "--interface", "gcan212", "--channel", f"{host}:{port}",
                        "--local-address", binding["local_address"],
                        "--interface-index", binding["interface_index"],
                        "--gateway-channel", gateway_channel, "gateway-probe")


def example_static_address(gateway, interfaces):
    """A same-/24 example address that no local NIC already uses (example only)."""
    network = ipaddress.IPv4Network(f"{gateway}/24", strict=False)
    used = {a["address"] for row in interfaces for a in row["addresses"]} | {str(gateway)}
    for number in [EXAMPLE_HOST_NUMBER, *range(EXAMPLE_HOST_NUMBER + 1, 254)]:
        candidate = str(network.network_address + number)
        if candidate not in used:
            return candidate
    return "<unused-same-subnet-ip>"


def setup_guide(gateway, port, status, interfaces):
    wired = [row for row in interfaces if row["kind"] == "wired" and row["enabled"]]
    # The port to name: the only wired one with a link; else the only enabled wired one (Thunderbolt ports are often
    # "UP" without a cable, so counting enabled ports alone left the placeholder on most MacBooks).
    linked = [row for row in wired if row.get("link_up")]
    chosen = linked[0] if len(linked) == 1 else (wired[0] if len(wired) == 1 else None)
    win_name = chosen["name"] if chosen and current_platform() == "win32" else "<wired-adapter-name>"
    mac_row = chosen if current_platform() == "darwin" else None
    mac_service = mac_row["name"] if mac_row else "<wired-service-name, e.g. USB 10/100/1000 LAN>"
    mac_device = mac_row["device"] if mac_row and mac_row.get("device") else "<wired-device-name, e.g. en5>"
    link_local = gateway in LINK_LOCAL
    guide = {"note": NO_CHANGES,
             "address_plan": "link_local" if link_local else "static",
             "windows": {"steps": [], "commands": []}, "macos": {"steps": [], "commands": []}}
    win, mac = guide["windows"], guide["macos"]
    cable = "Connect the host wired Ethernet port directly to the GCAN-212 Ethernet port, power on the gateway, and check that the link LED turns on"
    if status == "no_wired_link":
        win["steps"] += [cable, "Settings -> Network & internet -> Ethernet should show 'Connected'; USB Ethernet adapters must be recognized by Windows",
                         "If the adapter is disabled, enable it manually under Control Panel -> Network Connections"]
        mac["steps"] += [cable, "System Settings -> Network: the wired Ethernet interface should show 'Connected' (green dot); USB/Thunderbolt Ethernet adapters must be recognized"]
        win["commands"].append({"purpose": "Read-only adapter status check", "command":
                                "Get-NetAdapter | Select-Object Name,InterfaceIndex,Status,MediaType",
                                "requires": "Standard PowerShell, read-only"})
        mac["commands"].append({"purpose": "Read-only hardware port check", "command": "networksetup -listallhardwareports; ifconfig",
                                "requires": "Terminal, read-only"})
    elif status == "ambiguous":
        for side in (win, mac):
            side["steps"] += ["Unplug other wired Ethernet cables/adapters not connected to the gateway and re-check",
                              "Or pick one entry from wired_matches and run its command to bind the adapter explicitly"]
    elif status == "unreachable":
        for side in (win, mac):
            side["steps"] += [f"Verify the gateway IP is actually {gateway} (check with the vendor utility CANet-Wifi-Config-V5)",
                              f"Verify port {port}: CAN1 default is 4001, CAN2 default is 4002; gateway mode must be TCP Server",
                              "Each gateway channel accepts only one TCP connection: close the vendor utility or any other client using that channel",
                              "Verify Ethernet cable and gateway power supply"]
        mac["steps"].append("If macOS Local Network permission was previously denied: System Settings -> Privacy & Security -> Local Network, enable your terminal")
    elif link_local:
        win["steps"] += [cable,
                         f"Set wired adapter '{win_name}' to automatic IP (DHCP): Settings -> Network & internet -> Ethernet -> "
                         "IP assignment -> Edit -> Automatic (DHCP)",
                         "Without a DHCP server, Windows auto-assigns a 169.254.x.x address within ~1 minute; then re-check"]
        win["commands"].append({"purpose": "Switch wired adapter to automatic IP (DHCP)", "command":
                                f'netsh interface ipv4 set address name="{win_name}" source=dhcp',
                                "requires": "Administrator PowerShell, confirm and run manually"})
        mac["steps"] += [cable,
                         f"System Settings -> Network -> {mac_service} -> Details -> TCP/IP -> Configure IPv4: Using DHCP",
                         "Without a DHCP server, macOS auto-assigns a 169.254.x.x self-assigned IP; then re-check"]
        mac["commands"].append({"purpose": "Switch wired port to automatic IP (DHCP)", "command":
                                f'sudo networksetup -setdhcp "{mac_service}"',
                                "requires": "Administrator password, confirm and run manually in Terminal"})
    else:
        example = example_static_address(gateway, interfaces)
        mask = "255.255.255.0"
        common = (f"Example address {example}/{mask} is on the same subnet as gateway {gateway}; if the gateway uses a "
                  "smaller mask than /24, pick an address matching its configured mask. Leave default gateway/router blank "
                  "so Wi-Fi internet access is unaffected")
        overlap = "If Wi-Fi uses the same subnet, traffic to same-subnet hosts on Wi-Fi may route over Ethernet during testing; restore DHCP after testing"
        win["steps"] += [cable, f"Open Administrator PowerShell (confirm and run manually) and assign a temporary static IP to '{win_name}'",
                         common, overlap]
        win["commands"] += [
            {"purpose": "Assign temporary static IP", "command":
             f'netsh interface ipv4 set address name="{win_name}" source=static address={example} mask={mask}',
             "requires": "Administrator PowerShell, confirm and run manually"},
            {"purpose": "Restore automatic IP (DHCP) after testing", "command":
             f'netsh interface ipv4 set address name="{win_name}" source=dhcp',
             "requires": "Administrator PowerShell, confirm and run manually"}]
        mac["steps"] += [cable, f"System Settings -> Network -> {mac_service} -> Details -> TCP/IP -> Configure IPv4: Manually; "
                         f"IP address {example}, Subnet mask {mask}, leave Router blank", common, overlap,
                         "Alternatively, add a temporary alias using the command below (may clear on reboot or cable unplug)"]
        mac["commands"] += [
            {"purpose": "Add temporary IP alias (may clear on reboot or cable unplug)", "command":
             f"sudo ifconfig {mac_device} alias {example} netmask {mask}",
             "requires": "Administrator password, confirm and run manually in Terminal"},
            {"purpose": "Remove temporary IP alias after testing", "command": f"sudo ifconfig {mac_device} -alias {example}",
             "requires": "Administrator password, confirm and run manually in Terminal"}]
        guide["long_term"] = (f"Recommended: once approved, preconfigure the gateway to {PLANNED_GATEWAY}/255.255.0.0 "
                              "using the vendor utility so any directly attached host auto-assigns 169.254.x.x with zero host setup")
    return guide


def system_info(platform_name):
    return {"platform": platform_name, "os": platform.platform(), "machine": platform.machine(),
            "python": platform.python_version()}


# ---------------------------------------------------------------- public API
def resolve_binding(gateway_ip: str) -> dict:
    """Pick the single wired local IPv4 on the gateway's subnet (169.254.0.0/16 link-local counts).

    Returns {local_address, interface_index, interface_name, method, candidates} plus
    ``warnings`` / ``other_covering``. Raises ValueError when there is no
    candidate or more than one. Wi-Fi and other non-wired interfaces are never selected.
    """
    gateway, port = parse_gateway(gateway_ip)
    try:
        interfaces = list_interfaces()
    except RuntimeError as exc:
        raise ValueError(f"Unable to list local network adapters to resolve --local-address: {exc}; "
                         "specify --local-address and --interface-index explicitly") from exc
    report = analyze(gateway, interfaces)
    if report["status"] != "ready":
        extra = "; ".join(report["warnings"])
        raise ValueError(f"Unable to auto-resolve local address for GCAN-212: {report['message']}"
                         + (f". {extra}" if extra else "")
                         + f". Run python scripts/zeroerr.py gateway-check --gateway {gateway}:{port} for details and setup instructions")
    match = report["wired_matches"][0]
    return {"local_address": match["local_address"], "interface_index": match["interface_index"],
            "interface_name": match["interface_name"],
            "method": "auto_link_local" if match["match"] == "link_local" else "auto_same_subnet",
            "candidates": report["wired_matches"], "warnings": report["warnings"],
            "other_covering": report["other_covering"]}


def check(gateway, connect=True, gateway_channel=1, timeout=CONNECT_TIMEOUT):
    """Full gateway-check report (JSON-serializable)."""
    host, port = parse_gateway(gateway)
    platform_name = current_platform()
    report = {"ok": False, "status": None, "message": None,
              "gateway": {"host": str(host), "port": port, "gateway_channel": gateway_channel,
                          "address_plan": "link_local" if host in LINK_LOCAL else "static"},
              "system": system_info(platform_name), "changes_made": False}
    try:
        interfaces = list_interfaces(platform_name)
    except RuntimeError as exc:
        report.update(status="environment_error", message=f"Unable to list local network adapters: {exc}",
                      tcp_check={"attempted": False, "reason": "Network adapter list unavailable"}, next_command=None)
        return add_command_texts(report, "next_command", platform_name)
    analysis = analyze(host, interfaces)
    report.update(analysis)
    report["other_interface_covers_gateway"] = bool(analysis["other_covering"])
    for match in analysis["wired_matches"]:
        match["command"] = probe_command(host, port, match, gateway_channel)
        match["command_text"] = command_text(match["command"], platform_name)
        if platform_name == "win32":
            match["command_text_cmd"] = command_text_cmd(match["command"])
    status = analysis["status"]
    selected = analysis["wired_matches"][0] if status == "ready" else None
    report["selected"] = None if selected is None else {
        k: selected[k] for k in ("interface_name", "interface_index", "local_address", "prefix", "match")}
    if selected is None:
        report["tcp_check"] = {"attempted": False, "reason": "No single wired address selected"}
    elif not connect:
        report["tcp_check"] = {"attempted": False, "reason": "--no-connect: TCP connection test skipped"}
        report["message"] += "; TCP connection test skipped"
    else:
        report["tcp_check"] = tcp_check(host, port, selected["local_address"], selected["interface_index"],
                                        platform_name, timeout)
        if report["tcp_check"]["connected"]:
            report["message"] += f"; TCP connection to {host}:{port} succeeded (no data sent, closed immediately)"
        else:
            status = "unreachable"
            report["message"] = f"Selected wired address {selected['local_address']}, but TCP connection to {host}:{port} failed: " \
                                f"{report['tcp_check']['hint']}"
    report["status"] = status
    report["ok"] = status == "ready"
    if status == "ready":
        report["next_command"] = selected["command"]
    elif status == "ambiguous":
        report["next_command"] = None
    else:
        report["next_command"] = tool_command("gateway-check", "--gateway", f"{host}:{port}")
    add_command_texts(report, "next_command", platform_name)
    if status != "ready":
        report["setup_guide"] = setup_guide(host, port, status, interfaces)
    if platform_name == "darwin":
        report["notes"] = ["On first LAN access, macOS may prompt 'Allow to find devices on local networks' - click Allow; "
                           "if denied, enable your terminal under System Settings -> Privacy & Security -> Local Network"]
    return report


def gateway_type(value):
    try:
        parse_gateway(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc
    return value


def positive(value):
    number = float(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be greater than 0")
    return number


def build_parser():
    parser = argparse.ArgumentParser(
        prog="zeroerr.py gateway-check",
        description="GCAN-212 direct-link check: read-only scan of wired Ethernet adapters to find an address "
                    "on the gateway subnet, followed by a zero-payload TCP connection test on that adapter; "
                    "never modifies system or network settings.")
    parser.add_argument("--gateway", required=True, type=gateway_type,
                        help=f"Gateway IPv4[:port], default port {DEFAULT_PORT} (CAN1); e.g. {PLANNED_GATEWAY} or {FACTORY_GATEWAY}:4001")
    parser.add_argument("--gateway-channel", type=int, choices=(1, 2), default=1,
                        help="Gateway CAN channel written into the suggested gateway-probe command (default: 1)")
    parser.add_argument("--no-connect", action="store_true", help="Skip TCP connection test and check local adapters/IPs only")
    parser.add_argument("--timeout", type=positive, default=CONNECT_TIMEOUT, help="TCP connect timeout in seconds (default: 3)")
    return parser


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    args = build_parser().parse_args(argv)
    report = check(args.gateway, connect=not args.no_connect, gateway_channel=args.gateway_channel,
                   timeout=args.timeout)
    # ASCII only (non-ASCII escaped as \uXXXX): PowerShell 5.1 / a default subprocess on legacy code pages
    # and a UTF-8 console read the same JSON (2026-10-22 release review); --output files stay UTF-8.
    print(json.dumps(report, ensure_ascii=True), flush=True)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

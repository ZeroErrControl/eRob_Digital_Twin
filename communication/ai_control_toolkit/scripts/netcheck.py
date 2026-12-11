"""GCAN-212 直连检查（gateway-check）：只读判断本机有线网卡能否直接连上网关。

GCAN-212 是网口转 CAN 网关。电脑直连它时没有 DHCP，有线网口会自动得到 169.254.x.x
（Windows APIPA / macOS 自分配地址）。网关预先配置为 169.254.212.10/16 时，任何电脑直连
即与它同网段，无需改电脑设置；网关仍为出厂地址 192.168.1.10 时，电脑需要临时设置地址，
只能由客户本人确认后执行，本模块只给出说明和命令示例，从不执行。

系统查询全部只读：Windows 用 Get-NetAdapter / Get-NetIPAddress，macOS 用
networksetup -listallhardwareports 与 ifconfig。TCP 连通测试只在选中的有线网卡上建立连接后
立即关闭，不发送任何数据；--no-connect 可跳过。

公开函数 resolve_binding(gateway_ip) 供 canopen 的 --local-address auto 调用，签名保持不变。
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
DEFAULT_PORT = 4001  # 广成 GCAN-212 手册出厂值：CAN1 端口 4001（CAN2 为 4002），见 references/gcan212.md
PLANNED_GATEWAY = "169.254.212.10"  # 项目约定的网关预配置地址（掩码 255.255.0.0）；以网关实际配置为准
FACTORY_GATEWAY = "192.168.1.10"  # 广成 GCAN-212 手册出厂地址
EXAMPLE_HOST_NUMBER = 20  # 2026-10-20 现场直连实测用过 192.168.1.20；仅作临时设置示例的主机号
LINK_LOCAL = ipaddress.IPv4Network("169.254.0.0/16")
CONNECT_TIMEOUT = 3.0
STATUSES = ("ready", "no_wired_link", "no_matching_address", "ambiguous", "unreachable")
NO_CHANGES = "本工具只读查询，不会修改任何系统或网络设置；下列设置由客户本人确认后自行执行。"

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
        raise RuntimeError(f"查询超时（{timeout} s）：{command[0]}") from exc
    except OSError as exc:
        raise RuntimeError(f"无法运行 {command[0]}：{exc}") from exc
    return done.returncode, done.stdout or "", done.stderr or ""


# ---------------------------------------------------------------- addresses
def unicast(value):
    address = ipaddress.IPv4Address(str(value).strip())
    if (address.is_multicast or address.is_unspecified or address.is_loopback
            or int(address) == 0xFFFFFFFF):
        raise ValueError(f"网关地址 {value} 不是可直连的单播 IPv4 地址")
    return address


def parse_gateway(value):
    """'IP' or 'IP:port' -> (IPv4Address, port); port defaults to CAN1's 4001."""
    text = str(value).strip()
    host, sep, port = text.rpartition(":")
    if not sep:
        host, port = text, str(DEFAULT_PORT)
    if not port.isdecimal() or not 1 <= int(port) <= 65535:
        raise ValueError(f"网关格式为 IPv4[:端口]，例如 {PLANNED_GATEWAY} 或 {FACTORY_GATEWAY}:4001")
    try:
        return unicast(host), int(port)
    except ipaddress.AddressValueError as exc:
        raise ValueError(f"网关格式为 IPv4[:端口]，例如 {PLANNED_GATEWAY} 或 {FACTORY_GATEWAY}:4001") from exc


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
        raise RuntimeError((err or out).strip() or f"PowerShell 退出码 {code}")
    for line in reversed(out.splitlines()):
        try:
            return windows_interfaces(json.loads(line))
        except (json.JSONDecodeError, AttributeError):
            continue
    raise RuntimeError("PowerShell 没有返回网卡清单")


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
        raise RuntimeError(err.strip() or "无法列出网口（networksetup）")
    code, listing, err = _run(["/sbin/ifconfig"], 10)
    if code:
        raise RuntimeError(err.strip() or "无法读取网口地址（ifconfig）")
    return macos_interfaces(ports, listing)


def list_interfaces(platform_name=None):
    platform_name = platform_name or current_platform()
    if platform_name == "win32":
        return windows_inventory()
    if platform_name == "darwin":
        return macos_inventory()
    raise RuntimeError("此版本的网卡检查只支持 Windows 和 macOS")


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
                warnings.append(f"网卡「{row['name']}」的地址 {gateway} 与网关相同，存在地址冲突，不选用")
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
                warnings.append(f"有线网卡「{row['name']}」读不到网卡序号，不能限定连接网卡，不选用")
            else:
                matches.append(item)
    for item in others:
        label = "Wi-Fi" if item["kind"] == "wifi" else "其他网卡"
        warnings.append(f"{label}「{item['interface_name']}」{item['local_address']}/{item['prefix']} 也覆盖网关地址 "
                        f"{gateway}：程序只选有线网卡并把连接限定在该网卡，不会经它连接；"
                        "不限定网卡时系统可能把流量送往它，连到同地址的其他设备")
    result = {"wired_interfaces": [public_row(row) for row in wired], "wired_matches": matches,
              "pending_addresses": pending, "other_covering": others, "warnings": warnings}
    disabled = [row["name"] for row in wired if not row["enabled"]]
    if not linked:
        message = "没有已连通的有线网卡：检查网线是否直连电脑有线网口与 GCAN-212、网关是否上电"
        if disabled:
            message += f"；有线网卡 {'、'.join(map(str, disabled))} 处于禁用/不存在状态"
        if not wired:
            message = "本机没有识别到有线网卡：笔记本可使用 USB/雷电有线网卡，接好后重新检查"
        result.update(status="no_wired_link", message=message)
    elif len(matches) > 1:
        result.update(status="ambiguous", message=f"有 {len(matches)} 个有线地址都与网关 {gateway} 同网段，"
                      "不自动选择；断开不用的有线网卡，或从 wired_matches 中明确选择")
    elif matches:
        result.update(status="ready", message="找到唯一与网关同网段的有线地址")
    else:
        message = f"已连通的有线网卡上没有与网关 {gateway} 同网段的地址"
        if pending:
            message += "；有地址仍在分配中（非 Preferred），约 1 分钟后重新检查"
        if others:
            message += "；Wi-Fi 或其他网卡覆盖该地址，但不会选用"
        result.update(status="no_matching_address", message=message)
    return result


# ---------------------------------------------------------------- tcp
def connect_hint(exc, platform_name):
    code = getattr(exc, "errno", None)
    if isinstance(exc, ConnectionRefusedError) or code in (errno.ECONNREFUSED, 10061):
        return ("网关拒绝连接：核对端口（CAN1 出厂 4001、CAN2 出厂 4002）与 TCP Server 工作模式；"
                "网关每通道只接受一个 TCP 连接，关闭占用该通道的其他程序（如厂家配置工具）")
    if isinstance(exc, (socket.timeout, TimeoutError)) or code in (errno.ETIMEDOUT, 10060):
        return "连接超时：核对网关供电、网线与网关实际 IP（可用厂家配置工具查看）"
    if code in (errno.ENETUNREACH, 10051):
        return "网络不可达：所选有线网卡没有到网关的可用路由，按 setup_guide 处理本机地址"
    if code in (errno.EHOSTUNREACH, 10065):
        hint = "主机不可达：网关没有应答 ARP，核对网关地址、供电与网线"
        if platform_name == "darwin":
            hint += "；macOS 也可能是“本地网络”权限被拒绝（系统设置 → 隐私与安全性 → 本地网络）"
        return hint
    if code in (errno.EADDRNOTAVAIL, 10049):
        return "本机地址已不在该网卡上（地址刚变化），重新运行检查"
    return "连接失败：核对网关地址、端口、供电与网线"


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
    return "<同网段空闲地址>"


def setup_guide(gateway, port, status, interfaces):
    wired = [row for row in interfaces if row["kind"] == "wired" and row["enabled"]]
    # The port to name: the only wired one with a link; else the only enabled wired one (Thunderbolt ports are often
    # "UP" without a cable, so counting enabled ports alone left the placeholder on most MacBooks).
    linked = [row for row in wired if row.get("link_up")]
    chosen = linked[0] if len(linked) == 1 else (wired[0] if len(wired) == 1 else None)
    win_name = chosen["name"] if chosen and current_platform() == "win32" else "<有线网卡名称>"
    mac_row = chosen if current_platform() == "darwin" else None
    mac_service = mac_row["name"] if mac_row else "<有线网口名称，如 USB 10/100/1000 LAN>"
    mac_device = mac_row["device"] if mac_row and mac_row.get("device") else "<有线网口设备名，如 en5>"
    link_local = gateway in LINK_LOCAL
    guide = {"note": NO_CHANGES,
             "address_plan": "link_local" if link_local else "static",
             "windows": {"steps": [], "commands": []}, "macos": {"steps": [], "commands": []}}
    win, mac = guide["windows"], guide["macos"]
    cable = "用网线把电脑有线网口直接连到 GCAN-212 网口，网关上电，网口指示灯应亮"
    if status == "no_wired_link":
        win["steps"] += [cable, "设置 → 网络和 Internet → 以太网，应显示“已连接”；USB 网卡需被系统识别",
                         "网卡被禁用时，在“控制面板 → 网络连接”中由客户启用"]
        mac["steps"] += [cable, "系统设置 → 网络：有线网口应显示“已连接”（绿点）；USB/雷电网卡需被系统识别"]
        win["commands"].append({"purpose": "只读查看网卡状态", "command":
                                "Get-NetAdapter | Select-Object Name,InterfaceIndex,Status,MediaType",
                                "requires": "普通 PowerShell，只读"})
        mac["commands"].append({"purpose": "只读查看网口", "command": "networksetup -listallhardwareports; ifconfig",
                                "requires": "终端，只读"})
    elif status == "ambiguous":
        for side in (win, mac):
            side["steps"] += ["拔掉不用于网关的其他有线网线或网卡后重新检查",
                              "或从 wired_matches 中选一项，运行该项的 command 明确指定网卡"]
    elif status == "unreachable":
        for side in (win, mac):
            side["steps"] += [f"核对网关实际 IP 确为 {gateway}（厂家配置工具 CANet-Wifi-Config-V5 查看）",
                              f"核对端口 {port}：CAN1 出厂 4001，CAN2 出厂 4002；网关工作模式应为 TCP Server",
                              "网关每通道只接受一个 TCP 连接：关闭厂家配置工具或其他占用该通道的程序",
                              "核对网线与网关供电"]
        mac["steps"].append("macOS 若拒绝过“本地网络”授权：系统设置 → 隐私与安全性 → 本地网络，允许所用终端")
    elif link_local:
        win["steps"] += [cable,
                         f"有线网卡「{win_name}」设为自动获得 IP（DHCP）：设置 → 网络和 Internet → 以太网 → "
                         "IP 分配 → 编辑 → 自动(DHCP)",
                         "没有 DHCP 服务器时，Windows 约 1 分钟内自动分配 169.254.x.x，之后重新检查"]
        win["commands"].append({"purpose": "有线网卡改为自动获取地址", "command":
                                f'netsh interface ipv4 set address name="{win_name}" source=dhcp',
                                "requires": "管理员 PowerShell，客户确认后本人执行"})
        mac["steps"] += [cable,
                         f"系统设置 → 网络 → {mac_service} → 详细信息 → TCP/IP → 配置 IPv4：使用 DHCP",
                         "没有 DHCP 服务器时，macOS 自动分配 169.254.x.x（自分配 IP），之后重新检查"]
        mac["commands"].append({"purpose": "有线网口改为自动获取地址", "command":
                                f'sudo networksetup -setdhcp "{mac_service}"',
                                "requires": "管理员密码，客户确认后本人在终端执行"})
    else:
        example = example_static_address(gateway, interfaces)
        mask = "255.255.255.0"
        common = (f"示例地址 {example}/{mask} 与网关 {gateway} 同网段；若网关掩码小于 /24，按网关配置选同网段地址。"
                  "不填默认网关/路由器，避免影响 Wi-Fi 上网")
        overlap = "若 Wi-Fi 也在该网段，测试期间访问 Wi-Fi 局域网中同网段设备可能改走有线；测试结束恢复自动获取"
        win["steps"] += [cable, f"以管理员身份打开 PowerShell（客户确认后本人操作），给「{win_name}」临时设置静态地址",
                         common, overlap]
        win["commands"] += [
            {"purpose": "临时设置静态地址", "command":
             f'netsh interface ipv4 set address name="{win_name}" source=static address={example} mask={mask}',
             "requires": "管理员 PowerShell，客户确认后本人执行"},
            {"purpose": "测试结束恢复自动获取", "command":
             f'netsh interface ipv4 set address name="{win_name}" source=dhcp',
             "requires": "管理员 PowerShell，客户确认后本人执行"}]
        mac["steps"] += [cable, f"系统设置 → 网络 → {mac_service} → 详细信息 → TCP/IP → 配置 IPv4：手动；"
                         f"IP 地址 {example}，子网掩码 {mask}，路由器留空", common, overlap,
                         "也可用下方命令临时添加（重启或网线重插后可能失效，届时重新添加）"]
        mac["commands"] += [
            {"purpose": "临时添加地址（重启或网线重插后可能失效）", "command":
             f"sudo ifconfig {mac_device} alias {example} netmask {mask}",
             "requires": "管理员密码，客户确认后本人在终端执行"},
            {"purpose": "测试结束移除临时地址", "command": f"sudo ifconfig {mac_device} -alias {example}",
             "requires": "管理员密码，客户确认后本人在终端执行"}]
        guide["long_term"] = (f"推荐由负责人确认后，用厂家配置工具把网关预先配置为 {PLANNED_GATEWAY}/255.255.0.0；"
                              "之后任何电脑直连有线网口自动获得 169.254.x.x，无需改电脑设置")
    return guide


def system_info(platform_name):
    return {"platform": platform_name, "os": platform.platform(), "machine": platform.machine(),
            "python": platform.python_version()}


# ---------------------------------------------------------------- public API
def resolve_binding(gateway_ip: str) -> dict:
    """Pick the single wired local IPv4 on the gateway's subnet (169.254.0.0/16 link-local counts).

    Returns {local_address, interface_index, interface_name, method, candidates} plus
    ``warnings`` / ``other_covering``. Raises ValueError (Chinese message) when there is no
    candidate or more than one. Wi-Fi and other non-wired interfaces are never selected.
    """
    gateway, port = parse_gateway(gateway_ip)
    try:
        interfaces = list_interfaces()
    except RuntimeError as exc:
        raise ValueError(f"无法列出本机网卡，未能自动确定 --local-address：{exc}；"
                         "请明确指定 --local-address 与 --interface-index") from exc
    report = analyze(gateway, interfaces)
    if report["status"] != "ready":
        extra = "；".join(report["warnings"])
        raise ValueError(f"无法自动确定 GCAN-212 本机地址：{report['message']}"
                         + (f"。{extra}" if extra else "")
                         + f"。运行 python scripts/zeroerr.py gateway-check --gateway {gateway}:{port} 查看详情与设置说明")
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
        report.update(status="environment_error", message=f"无法列出本机网卡：{exc}",
                      tcp_check={"attempted": False, "reason": "网卡清单不可用"}, next_command=None)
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
        report["tcp_check"] = {"attempted": False, "reason": "没有唯一选中的有线地址"}
    elif not connect:
        report["tcp_check"] = {"attempted": False, "reason": "--no-connect：未做 TCP 连接测试"}
        report["message"] += "；未做 TCP 连接测试"
    else:
        report["tcp_check"] = tcp_check(host, port, selected["local_address"], selected["interface_index"],
                                        platform_name, timeout)
        if report["tcp_check"]["connected"]:
            report["message"] += f"；TCP 连接 {host}:{port} 成功（未发送数据，已立即关闭）"
        else:
            status = "unreachable"
            report["message"] = f"已选有线地址 {selected['local_address']}，但 TCP 连接 {host}:{port} 失败：" \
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
        report["notes"] = ["macOS 首次访问局域网设备时可能弹出“允许查找并连接本地网络上的设备”，请点允许；"
                           "拒绝后在 系统设置 → 隐私与安全性 → 本地网络 中打开所用终端"]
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
        raise argparse.ArgumentTypeError("必须大于 0")
    return number


def build_parser():
    parser = argparse.ArgumentParser(
        prog="zeroerr.py gateway-check",
        description="GCAN-212 直连检查：只读列出本机有线网卡，找出与网关同网段的有线地址，"
                    "在该网卡上做一次不发数据的 TCP 连接测试；不修改任何系统或网络设置。")
    parser.add_argument("--gateway", required=True, type=gateway_type,
                        help=f"网关 IPv4[:端口]，端口默认 {DEFAULT_PORT}（CAN1）；如 {PLANNED_GATEWAY} 或 {FACTORY_GATEWAY}:4001")
    parser.add_argument("--gateway-channel", type=int, choices=(1, 2), default=1,
                        help="写进下一条 gateway-probe 命令的网关 CAN 口，默认 1")
    parser.add_argument("--no-connect", action="store_true", help="跳过 TCP 连接测试，只检查本机网卡与地址")
    parser.add_argument("--timeout", type=positive, default=CONNECT_TIMEOUT, help="TCP 连接超时秒数，默认 3")
    return parser


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    args = build_parser().parse_args(argv)
    report = check(args.gateway, connect=not args.no_connect, gateway_channel=args.gateway_channel,
                   timeout=args.timeout)
    # ASCII only (Chinese as \uXXXX): PowerShell 5.1 / a default subprocess on code page 936 and a UTF-8
    # console read the same JSON (2026-10-22 release review); --output files stay UTF-8.
    print(json.dumps(report, ensure_ascii=True), flush=True)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

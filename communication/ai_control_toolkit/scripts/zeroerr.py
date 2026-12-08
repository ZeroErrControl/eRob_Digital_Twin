"""Discover the connected standard-protocol transport (CANopen / EtherCAT), then dispatch to the backend."""
from __future__ import annotations

import argparse
import ctypes
import glob
import importlib.util
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
ENTRIES = {
    "canopen": ROOT / "canopen/scripts/zeroerr_canopen.py",
    "ethercat": ROOT / "ethercat/scripts/zeroerr_ethercat.py",
}
NPCAP_URL = "https://npcap.com/#download"
DEFAULT_CAN_ADAPTER = {
    "channel": 0,
    "device_type": 4,
    "device_index": 0,
    "bitrate": 1000000,
}


def emit(value):
    print(json.dumps(value, ensure_ascii=False), flush=True)


def run_json(command, timeout=45, env=None):
    try:
        completed = subprocess.run(command, capture_output=True, encoding="utf-8",
                                   errors="replace", timeout=timeout, env=env)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": f"探测超时（{timeout} s）"}
    for line in reversed(completed.stdout.splitlines()):
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            pass
    return {"ok": False, "error": (completed.stderr or completed.stdout).strip() or
            f"Command exited {completed.returncode}"}


def windows_environment():
    if sys.platform != "win32":
        return {"platform": sys.platform, "error": "当前工具包自动发现入口适用于 Windows x64"}
    script = """
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$ErrorActionPreference = 'Stop'
$wired = @(Get-NetAdapter -Physical | Where-Object {
    $_.Status -eq 'Up' -and [string]$_.MediaType -eq '802.3'
} | Select-Object Name, InterfaceDescription, InterfaceGuid)
$driver = Get-Service npcap -ErrorAction SilentlyContinue
[pscustomobject]@{
    wired = $wired
    npcap = $(if ($driver) { [string]$driver.Status } else { 'missing' })
} | ConvertTo-Json -Compress -Depth 4
"""
    result = run_json(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", script], 15)
    result["platform"] = sys.platform
    result["python_bits"] = struct.calcsize("P") * 8
    result["pysoem"] = importlib.util.find_spec("pysoem") is not None
    try:
        ctypes.WinDLL(str(Path(os.environ["SystemRoot"]) / "System32/wpcap.dll"))
        result["pcap_api"] = True
    except OSError as exc:
        result["pcap_api"] = False
        result["pcap_error"] = str(exc)
    return result


def parse_macos_ports(text):
    ports = []
    for block in re.split(r"\n\s*\n", text):
        label = re.search(r"^Hardware Port:\s*(.+)$", block, re.M)
        device = re.search(r"^Device:\s*(\S+)$", block, re.M)
        if label and device and not re.search(r"wi-?fi|airport|bluetooth|bridge", label[1], re.I):
            ports.append({"Name": label[1], "InterfaceGuid": device[1]})
    return ports


def macos_environment():
    listing = subprocess.run(["/usr/sbin/networksetup", "-listallhardwareports"],
                             capture_output=True, text=True, timeout=10)
    if listing.returncode:
        return {"platform": "darwin", "error": listing.stderr.strip() or "无法列出有线网口"}
    wired = []
    for nic in parse_macos_ports(listing.stdout):
        status = subprocess.run(["/sbin/ifconfig", nic["InterfaceGuid"]],
                                capture_output=True, text=True, timeout=5)
        if re.search(r"status:\s*active\b", status.stdout):
            wired.append(nic)
    bpf = glob.glob("/dev/bpf*")
    return {"platform": "darwin", "python_bits": struct.calcsize("P") * 8,
            "pysoem": importlib.util.find_spec("pysoem") is not None,
            "wired": wired, "bpf_access": os.geteuid() == 0 or any(
                os.access(path, os.R_OK | os.W_OK) for path in bpf)}


def host_environment():
    if sys.platform == "darwin":
        return macos_environment()
    return windows_environment()


def ethercat_requirements(env):
    issues = []
    if env.get("python_bits") != 64:
        issues.append({"component": "python", "action": "使用 64 位 Python 3.11 或更新版本"})
    if env.get("platform") == "darwin":
        if not env.get("bpf_access"):
            issues.append({"component": "bpf_permissions", "action": "使用 sudo 和当前虚拟环境 Python 的绝对路径运行 discover/connect；macOS 不安装 Npcap",
                           "command": ["sudo", sys.executable, "scripts/zeroerr.py", "detect"]})
    elif env.get("npcap") == "missing":
        issues.append({"component": "npcap", "action": "安装 Npcap，勾选 WinPcap API-compatible Mode，安装后重新运行 detect",
                       "url": NPCAP_URL})
    elif env.get("npcap") != "Running":
        issues.append({"component": "npcap", "action": "Npcap 服务未运行，请启动该服务后重新探测"})
    elif not env.get("pcap_api"):
        issues.append({"component": "npcap", "action": "重新安装 Npcap 并勾选 WinPcap API-compatible Mode",
                       "url": NPCAP_URL})
    if not env.get("pysoem"):
        issues.append({"component": "pysoem", "action": "为当前 Python 安装 PySOEM",
                       "command": [sys.executable, "-m", "pip", "install", "pysoem>=1.1.12"]})
    return issues


def active_ethercat():
    try:
        request = urllib.request.Request("http://127.0.0.1:8792/", data=b'{"action":"ping"}',
                                         headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(request, timeout=0.4) as response:
            if json.load(response).get("service") != "zeroerr-ethercat":
                return None
        request.data = b'{"action":"status"}'
        with urllib.request.urlopen(request, timeout=1) as response:
            return json.load(response)
    except (OSError, ValueError):
        return None


def endpoint(transport, **values):
    prefix = [sys.executable, "scripts/zeroerr.py", transport]
    if transport == "canopen":
        prefix += values.get("backend_args", [])
        prefix += ["--can-id", str(values["can_id"])]
    else:
        prefix += ["--interface", values["interface"], "--slave", str(values["slave"])]
    return {"transport": transport, "protocol": transport, **values, "command_prefix": prefix}


def classify(env, can, ethercat, active=None):
    can_probes = can.get("probes", [can])
    connections = {}
    for probe in can_probes:
        transport = probe.get("transport", "canopen")
        if transport not in ENTRIES:
            continue
        for node in probe.get("responding_ids", []):
            key = (probe.get("adapter_key", "default"), node)
            route = endpoint(transport, can_id=node, backend_args=probe.get("backend_args", []),
                             adapter_key=key[0], physical_transport="can")
            connections.setdefault(key, {})[transport] = route
    candidates = []
    for routes in connections.values():
        chosen = dict(routes["canopen"])
        chosen["available_protocols"] = [r["protocol"] for r in routes.values()]
        chosen["routes"] = list(routes.values())
        candidates.append(chosen)
    for probe in ethercat:
        for slave in probe.get("slaves", []):
            candidates.append(endpoint("ethercat", interface=probe["interface"], slave=slave["slave"],
                                       name=slave.get("name"), vendor_id=slave.get("vendor_id")))
    if active and active.get("ok"):
        candidates.append(endpoint("ethercat", interface=active["interface"], slave=active["slave"],
                                   service_running=True))
    issues = ethercat_requirements(env)
    result = {"ok": len(candidates) == 1, "candidates": candidates,
              "selected": candidates[0] if len(candidates) == 1 else None,
              "ethercat_environment": {**env, "requirements": issues},
              "can_probe": can, "ethercat_probes": ethercat}
    if len(candidates) == 1:
        selected = candidates[0]
        result["status"] = "ready"
        if selected["transport"] == "ethercat":
            result["next_command"] = selected["command_prefix"] + (["state", "read", "Pos", "ErrorCode"]
                                        if selected.get("service_running") else ["connect"])
        else:
            result["next_command"] = selected["command_prefix"] + ["state", "read", "ProductCode", "Statusword", "ErrorCode"]
    elif len(candidates) > 1:
        result.update(status="select_device", message="多台设备响应，请选择控制对象；沿用上方返回的地址")
    elif issues and env.get("wired"):
        result.update(status="ethercat_setup_required",
                      message="有线网口已连通，EtherCAT 环境尚未就绪；按 requirements 安装或处理后重新探测")
    elif can.get("setup_required"):
        result.update(status="can_setup_required", message=can.get("message"))
    else:
        result.update(status="no_device", message="未发现模组响应；查看探测错误及供电、连接，CANopen 默认扫描 1–64")
    return result


def can_adapter_config():
    return dict(DEFAULT_CAN_ADAPTER)


def can_discovery(args):
    interface = args.can_interface or os.environ.get("ZEROERR_CAN_INTERFACE")
    channel = args.can_channel if args.can_channel is not None else os.environ.get("ZEROERR_CAN_CHANNEL")
    connection = can_adapter_config()
    configs = []
    inventory = {}
    if interface:
        if channel is None:
            return {"setup_required": True, "message": "指定 --can-interface 时同时提供 --can-channel"}
        configs.append({"interface": interface, "channel": str(channel)})
    else:
        # Adapter inventory does not send frames. Serial ports remain candidates.
        inventory = run_json([sys.executable, "-B", str(ENTRIES["canopen"]), "adapters"])
        if sys.platform == "win32":
            configs.append({"interface": "ecan", "channel": str(connection["channel"])})
        configs.extend(inventory.get("adapters", []))
    if not configs:
        return {"setup_required": True, "message": "未发现兼容 CAN 适配器；SLCAN 请指定 --can-interface slcan --can-channel 串口；Mac 使用 gs_usb / SLCAN，Windows DLL 不适用于 Mac",
                "adapters": inventory}
    probes = []
    seen = set()
    for config in configs:
        interface, channel = config["interface"], str(config["channel"])
        key = f"{interface}:{channel}"
        if key in seen:
            continue
        seen.add(key)
        flags = ["--interface", interface, "--channel", channel]
        if interface == "ecan":
            flags += ["--device-type", str(connection["device_type"]),
                      "--device-index", str(connection["device_index"]),
                      "--bitrate", str(connection["bitrate"])]
        command, env = backend_command("canopen", [*flags, "discover"])
        probe = run_json(command, env=env)
        probe.update(transport="canopen", backend_args=flags, adapter_key=key)
        probes.append(probe)
    return {"probes": probes, "adapters": inventory}


def backend_environment(transport, flags):
    return os.environ.copy()


def backend_command(transport, flags):
    env = backend_environment(transport, flags)
    return [sys.executable, "-B", str(ENTRIES[transport]), *list(flags)], env


def detect(args=None):
    args = args or argparse.Namespace(can_interface=None, can_channel=None)
    env = host_environment()
    if "error" in env:
        return {"ok": False, "status": "environment_error", "environment": env}
    # Each backend owns its adapter; discovery calls are sequential.
    active = active_ethercat()
    probes = []
    if not active and not ethercat_requirements(env):
        for nic in env.get("wired", []):
            interface = nic["InterfaceGuid"]
            result = run_json([sys.executable, "-B", str(ENTRIES["ethercat"]),
                               "--interface", interface, "discover"], 15)
            result.setdefault("interface", interface)
            probes.append(result)
    can = can_discovery(args)
    return classify(env, can, probes, active)


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] in ENTRIES:
        command, env = backend_command(argv[0], argv[1:])
        return subprocess.call(command, env=env)
    parser = argparse.ArgumentParser(description="ZeroErr Windows/macOS CANopen / EtherCAT 模组通讯")
    parser.add_argument("action", nargs="?", choices=["detect"], default="detect")
    parser.add_argument("--can-interface", help="ecan / slcan / gs_usb 或其他 python-can 兼容后端")
    parser.add_argument("--can-channel", help="SLCAN 串口路径、ecan 通道号或 gs_usb 设备序号")
    args = parser.parse_args(argv)
    try:
        result = detect(args)
        emit(result)
        return 0 if result["ok"] else 1
    except Exception as exc:
        emit({"ok": False, "error": f"{type(exc).__name__}: {exc}"})
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

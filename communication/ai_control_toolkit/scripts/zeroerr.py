"""Discover the connected transport, then dispatch to the bundled backend."""
from __future__ import annotations

import ctypes
import argparse
import glob
import importlib.util
import json
import os
import re
from pathlib import Path
import struct
import subprocess
import sys
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = str(Path(__file__).resolve())  # next commands name this entry by absolute path: they work from any directory
ENTRIES = {
    "canopen": ROOT / "canopen/scripts/zeroerr_canopen.py",
    "ethercat": ROOT / "ethercat/scripts/zeroerr_ethercat.py",
}
NPCAP_URL = "https://npcap.com/#download"


def emit(value):
    # ASCII only (Chinese as \uXXXX): PowerShell 5.1 / a default subprocess on code page 936 and a UTF-8
    # console read the same JSON (2026-10-22 release review); --output files stay UTF-8.
    print(json.dumps(value, ensure_ascii=True), flush=True)


def run_json(command, timeout=45):
    try:
        completed = subprocess.run(command, capture_output=True, encoding="utf-8",
                                   errors="replace", timeout=timeout)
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
    root = os.geteuid() == 0
    return {"platform": "darwin", "python_bits": struct.calcsize("P") * 8,
            "pysoem": importlib.util.find_spec("pysoem") is not None, "running_as_root": root,
            "wired": wired, "bpf_access": root or any(os.access(path, os.R_OK | os.W_OK) for path in bpf)}


def host_environment():
    if sys.platform == "darwin":
        return macos_environment()
    return windows_environment()


def ethercat_requirements(env):
    issues = []
    if env.get("python_bits") != 64:
        issues.append({"component": "python", "action": "使用 64 位 Python 3.10 或更新版本"})
    if env.get("platform") == "darwin":
        if not env.get("bpf_access"):
            issues.append({"component": "bpf_permissions",
                           "action": "BPF 权限不足：用 sudo 和当前虚拟环境 Python 的绝对路径运行 detect（下方 command，"
                                     "密码由客户在终端输入）；detect 不主动初始化总线。新建 connect 需另获整链初始化授权并加 --allow-init"
                                     "（服务以 root 常驻，之后普通用户命令复用）；macOS 不安装 Npcap",
                           "command": ["sudo", sys.executable, SCRIPT, "detect"]})
    elif env.get("npcap") == "missing":
        issues.append({"component": "npcap", "action": "安装 Npcap，勾选 WinPcap API-compatible Mode，安装后重新运行 detect",
                       "url": NPCAP_URL})
    elif env.get("npcap") != "Running":
        issues.append({"component": "npcap", "action": "Npcap 服务未运行，请启动该服务后重新探测"})
    elif not env.get("pcap_api"):
        issues.append({"component": "npcap", "action": "重新安装 Npcap 并勾选 WinPcap API-compatible Mode",
                       "url": NPCAP_URL})
    if not env.get("pysoem"):
        issues.append(pysoem_install(env.get("platform")))
    return issues


def pysoem_install(platform_name):
    """Same commands as selfcheck --ethercat: inside a venv the current interpreter installs
    ethercat/requirements.txt; outside one the package .venv is created first and its interpreter installs."""
    selfcheck = load_sibling("selfcheck")
    install = selfcheck.install_command("ethercat/requirements.txt", platform_name)
    if selfcheck.in_virtualenv():
        return {"component": "pysoem", "command": install,
                "action": "用当前虚拟环境的 Python 安装 EtherCAT 依赖（-r ethercat/requirements.txt，客户确认后本人执行），"
                          "装好后重新运行 detect"}
    return {"component": "pysoem", "command": selfcheck.venv_create_command(), "install_command": install,
            "action": "当前解释器不在虚拟环境中：先在工具包根目录建 .venv（command），再用 .venv 的 Python 安装 EtherCAT "
                      f"依赖（install_command），之后用 {install[0]} 重新运行 detect；不要往系统 Python 里安装"
                      "（客户确认后本人执行）"}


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
    prefix = [sys.executable, SCRIPT, transport]
    if transport == "canopen":
        prefix += values.get("backend_args", [])
        prefix += ["--can-id", str(values["can_id"])]
    else:
        prefix += ["--interface", values["interface"], "--slave", str(values["slave"])]
    return {"transport": transport, **values, "command_prefix": prefix}


def active_slaves(active):
    """Slave numbers served by a running EtherCAT service.

    Multi-slave status only carries the ``slaves`` list; the flat ``slave`` field
    is present for single-slave chains (ethercat_runtime.Runtime.status).
    """
    numbers = [entry.get("slave") for entry in active.get("slaves") or [] if isinstance(entry, dict)]
    if not numbers and active.get("slave") is not None:
        numbers = [active["slave"]]
    return [number for number in dict.fromkeys(numbers) if isinstance(number, int)]


def classify(env, can, ethercat, active=None):
    can_probes = can.get("probes", [can])
    candidates = [endpoint("canopen", can_id=node, backend_args=probe.get("backend_args", []))
                  for probe in can_probes for node in probe.get("responding_ids", [])]
    for probe in ethercat:
        for slave in probe.get("slaves", []):
            candidates.append(endpoint("ethercat", interface=probe["interface"], slave=slave["slave"],
                                       name=slave.get("name"), vendor_id=slave.get("vendor_id")))
    if active and active.get("ok"):
        for number in active_slaves(active):
            candidates.append(endpoint("ethercat", interface=active["interface"], slave=number,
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
            if selected.get("service_running"):
                result["next_command"] = selected["command_prefix"] + ["state", "read", "Pos", "ErrorCode"]
            else:
                # detect ran under sudo on a Mac (BPF): the service needs the same rights, so connect keeps sudo.
                sudo = ["sudo"] if env.get("platform") == "darwin" and env.get("running_as_root") else []
                result["next_command"] = sudo + selected["command_prefix"] + ["connect"]
                result["next_command_requires_confirmation"] = True
                result["initialization_notice"] = ("connect 新建周期主站会初始化整条链并写通信/控制状态；"
                                                   "需另获操作者授权后显式加 --allow-init，不能当只读自动执行")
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
        result.update(status="no_device", message="未发现模组响应；查看探测错误及供电、连接，CAN 默认扫描 1–64")
    return result


def can_discovery(args):
    backend_args = []
    interface = args.can_interface or os.environ.get("ZEROERR_CAN_INTERFACE")
    channel = args.can_channel if args.can_channel is not None else os.environ.get("ZEROERR_CAN_CHANNEL")
    if channel is None and getattr(args, "can_channels", None):
        channel = args.can_channels.split(",")[0]

    def probe_backend(flags):
        flags = list(flags)
        if getattr(args, "can_bitrate", None):
            flags += ["--bitrate", str(args.can_bitrate)]
        if getattr(args, "can_serial_baud", None):
            flags += ["--serial-baud", str(args.can_serial_baud)]
        for attr, option in (("can_local_address", "--local-address"),
                             ("can_interface_index", "--interface-index"),
                             ("can_gateway_channel", "--gateway-channel")):
            if interface == "gcan212" and getattr(args, attr, None) is not None:
                flags += [option, str(getattr(args, attr))]
        scan = []
        for attr, option in (("can_candidates", "--candidates"), ("can_channels", "--channels"),
                             ("can_device_indices", "--device-indices")):
            if getattr(args, attr, None):
                scan += [option, str(getattr(args, attr))]
        count = len((getattr(args, "can_channels", None) or "0").split(","))
        count *= len((getattr(args, "can_device_indices", None) or "0").split(","))
        result = run_json([sys.executable, "-B", str(ENTRIES["canopen"]), *flags, "discover", *scan],
                          timeout=max(60, count * 40) if interface == "gcan212" else max(45, count * 15))
        result.setdefault("backend_args", flags)
        return result
    if interface:
        if channel is None:
            return {"setup_required": True, "message": "指定 --can-interface 时同时提供 --can-channel"}
        backend_args = ["--interface", interface, "--channel", channel]
    else:
        configs = run_json([sys.executable, "-B", str(ENTRIES["canopen"]), "adapters"])
        if not configs.get("adapters"):
            return {"setup_required": True, "adapters": configs, "message": (
                "未发现 USB-CAN/SLCAN/gs_usb 适配器（Windows USB-CAN 用包内 DLL，Mac 不适用）。"
                "接 GCAN-212 网关时先运行 `python scripts/zeroerr.py gateway-check --gateway <网关IP>`，"
                "按返回的 next_command_text 继续（默认只读，控制需逐条加 --gcan-allow-control）；"
                "离线演练用 `--can-interface virtual --can-channel 1`。")}
        probes = []
        for config in configs["adapters"]:
            flags = ["--interface", config["interface"], "--channel", str(config["channel"])]
            probe = probe_backend(flags)
            probes.extend(probe.get("probes", [probe]))
        return {"probes": probes}
    return probe_backend(backend_args)


def can_only_detect(args, interface):
    """gcan212 and virtual: CAN discovery only, no host NIC or EtherCAT probing.

    gcan212's Ethernet link carries TCP/CAN and must not be probed with EtherCAT;
    virtual is an offline simulation and touches no hardware at all.
    """
    simulated = interface == "virtual"
    can_result = can_discovery(args)
    candidates = [endpoint("canopen", can_id=node, backend_args=probe.get("backend_args", []))
                  for probe in can_result.get("probes", [can_result])
                  for node in probe.get("responding_ids", [])]
    complete = can_result.get("scan_complete", False)
    result = {"ok": complete and len(candidates) == 1, "candidates": candidates,
              "selected": candidates[0] if complete and len(candidates) == 1 else None,
              "can_probe": can_result, "ethercat_probes": []}
    if simulated:
        result.update(simulated=True, simulation_note="离线模拟总线（virtual）：节点与数值均为模拟值，不代表真实设备")
    else:
        result["read_only"] = True
    if can_result.get("setup_required"):
        result.update(status="can_setup_required", message=can_result.get("message"))
    elif not complete:
        result.update(status="scan_incomplete", message="发现未完整结束；保留已响应候选，先处理探测错误")
    elif len(candidates) == 1:
        if simulated:
            result.update(status="ready", next_command=candidates[0]["command_prefix"] +
                          ["state", "read", "ProductCode", "Statusword", "ErrorCode"])
        else:
            result.update(status="read_only_ready",
                          next_command=candidates[0]["command_prefix"] + ["identity-state"])
    elif len(candidates) > 1:
        result.update(status="select_device", message="多个模拟节点响应（模拟结果），请明确选择对象" if simulated
                      else "多个ZeroErr节点响应，请明确选择读取对象")
    elif simulated:
        result.update(status="no_device", message="离线模拟总线上没有模拟节点响应（模拟结果）；"
                      "--can-channel 指定模拟节点，如 1 或 1,2；empty 表示空总线")
    else:
        result.update(status="no_joint_response",
                      message="尚无ZeroErr身份响应；查看网口/网关错误与CAN1实际速率、供电和接线")
    return result


def ethercat_interface_key(name, platform_name):
    """Compare the same Windows NIC in GUID shorthand or the full NPF path; no adapter access."""
    value = str(name or "")
    if platform_name == "win32":
        if not value.lower().startswith("\\device\\"):
            value = "\\Device\\NPF_" + value
        return value.lower()
    return value


def detect(args=None):
    args = args or argparse.Namespace(can_interface=None, can_channel=None)
    interface = args.can_interface or os.environ.get("ZEROERR_CAN_INTERFACE")
    ec_interface = getattr(args, "ethercat_interface", None)
    allow_ec_init = getattr(args, "allow_ethercat_init", False)
    if allow_ec_init and not ec_interface:
        raise ValueError("--allow-ethercat-init 必须同时指定 --ethercat-interface，只初始化获准的一个网口")
    if interface in ("gcan212", "virtual") and (ec_interface or allow_ec_init):
        raise ValueError("CAN 网关/离线探测不能混用 EtherCAT 初始化参数；请分别执行")
    if interface in ("gcan212", "virtual"):
        return can_only_detect(args, interface)
    env = host_environment()
    if "error" in env:
        return {"ok": False, "status": "environment_error", "environment": env}
    # Each backend owns its adapter; discovery calls are sequential.
    active = active_ethercat()
    if ec_interface and active and (ethercat_interface_key(active.get("interface"), env.get("platform"))
                                    != ethercat_interface_key(ec_interface, env.get("platform"))):
        return {"ok": False, "status": "ethercat_service_interface_mismatch",
                "message": "已有 EtherCAT 服务占用另一网口；本次未初始化、未探测其他总线",
                "requested_interface": ec_interface, "service_interface": active.get("interface")}
    probes = []
    if not active and not ethercat_requirements(env) and ec_interface and allow_ec_init:
        result = run_json([sys.executable, "-B", str(ENTRIES["ethercat"]),
                           "--interface", ec_interface, "--allow-init", "discover"], 15)
        result.setdefault("interface", ec_interface)
        probes.append(result)
    # An explicitly selected EtherCAT NIC does not authorize a parallel scan of CAN adapters.
    can = {} if ec_interface else can_discovery(args)
    result = classify(env, can, probes, active)
    result["ethercat_detection"] = ("existing_service" if active else "initialized_selected_interface"
                                    if any(p.get("initialization_performed") is True for p in probes)
                                    else "probe_attempted_selected_interface" if probes else "not_probed")
    if not active and not probes:
        note = ("本次未主动探测 EtherCAT。发现真实从站会初始化整条链；先确认接的是 EtherCAT 关节、选定网口并获授权，"
                "再用 detect --ethercat-interface <网口> --allow-ethercat-init；GCAN-212 的网线不能这样探测")
        result["ethercat_notice"] = note
        if not result["candidates"] and not ethercat_requirements(env):
            result.update(status="ethercat_not_probed", message=note)
    return result


ENTRY_HELP = """入口（在工具包根目录运行，python 指本工具包虚拟环境的解释器）：
  detect                 发现 CANopen / 读取已有 EtherCAT 服务；新 EtherCAT 总线须指定网口并获初始化授权
  canopen ...            CANopen 协议入口（含 --interface virtual 离线模拟、gcan212 网关）；canopen --help 查看
  ethercat ...           EtherCAT 协议入口；ethercat --help 查看
  units ...              物理量与驱动计数换算；units --help 查看
  gateway-check --gateway IP[:端口]
                         GCAN-212 直连检查：本机有线网卡、同网段地址、TCP 连通；不修改任何网络设置
  selfcheck [--gateway IP[:端口]] [--ethercat]
                         本机环境自检（Python、依赖、有线网卡、Npcap/BPF）；Mac 到手先运行

示例：
  python scripts/zeroerr.py selfcheck
  python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
  python scripts/zeroerr.py detect --can-interface virtual --can-channel 1"""


def load_sibling(name):
    """Import a module from this scripts directory under its own name (shared with tests)."""
    folder = str(Path(__file__).resolve().parent)
    if folder not in sys.path:
        sys.path.insert(0, folder)
    return importlib.import_module(name)


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "units":
        spec = importlib.util.spec_from_file_location("zeroerr_units", Path(__file__).with_name("units.py"))
        units = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(units)
        return units.main(argv[1:])
    if argv and argv[0] == "gateway-check":
        return load_sibling("netcheck").main(argv[1:])
    if argv and argv[0] == "selfcheck":
        return load_sibling("selfcheck").main(argv[1:])
    if argv and argv[0] in ENTRIES:
        # The backend's --help / usage names this public entry (zeroerr.py canopen ...), not its internal file.
        env = dict(os.environ, ZEROERR_PROG=f"zeroerr.py {argv[0]}")
        return subprocess.call([sys.executable, "-B", str(ENTRIES[argv[0]]), *argv[1:]], env=env)
    parser = argparse.ArgumentParser(prog="zeroerr.py", description="ZeroErr CANopen / EtherCAT 公开协议工具包",
                                     epilog=ENTRY_HELP, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", nargs="?", choices=["detect"], default="detect",
                        help="detect（默认）；其他入口见下方列表")
    parser.add_argument("--can-interface", help="ecan / gcan212（默认只读）/ virtual（离线模拟，不接硬件）/ "
                                                "gs_usb / slcan / pcan / kvaser 等")
    parser.add_argument("--can-channel", help="SLCAN 串口路径或 gs_usb 设备序号；gcan212 为 IP:端口；"
                                              "virtual 为模拟节点，如 1、1,2 或 empty")
    parser.add_argument("--can-local-address", help="GCAN-212直连网卡的本机IPv4")
    parser.add_argument("--can-interface-index", type=int, help="GCAN-212直连网卡序号")
    parser.add_argument("--can-gateway-channel", type=int, choices=(1, 2), default=1)
    parser.add_argument("--can-channels", help="依次检查的 CAN 通道列表，如 0,1")
    parser.add_argument("--can-device-indices", help="GCAN 设备序号列表，如 0,1")
    parser.add_argument("--can-candidates", help="Node ID 候选，默认 1-64，可指定 1-127")
    parser.add_argument("--can-bitrate", type=int, help="CAN 总线速率，默认 1000000")
    parser.add_argument("--can-serial-baud", type=int, help="SLCAN 串口速率，默认 115200")
    parser.add_argument("--ethercat-interface", help="明确要初始化/探测的 EtherCAT 网口；不自动遍历其他有线网口")
    parser.add_argument("--allow-ethercat-init", action="store_true",
                        help="已获操作者对指定网口整条链的初始化授权；只读请求不能自动加此项")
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

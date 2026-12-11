"""本机环境自检（selfcheck）：Mac 到手先运行这一个，也适用于 Windows。

逐项检查 Python 版本与位数/架构、依赖、有线网卡、（Windows）Npcap、（macOS）BPF 权限，
给了 --gateway 时再做 GCAN-212 直连检查（netcheck）。每项给 ok/warn/fail 与中文建议，
最后给总结论与下一条命令。

只读：不安装任何东西、不改任何系统或网络设置；建议中的安装/设置命令由客户确认后本人执行。
"""
from __future__ import annotations

import argparse
import glob
import importlib.metadata
import importlib.util
import json
import os
from pathlib import Path
import platform
import re
import struct
import sys

import netcheck

ROOT = Path(__file__).resolve().parents[1]
MIN_PYTHON = (3, 10)  # README / references/macos.md：Python 3.10 或更新
NPCAP_URL = "https://npcap.com/#download"
LEVELS = {"ok": 0, "warn": 1, "fail": 2}
# (发行包名, 导入名, 用途, 何时必需)：canopen/python-can 用 CANopen 时必需（不加 --ethercat，或给了 --gateway）；
# pyserial 只用于 SLCAN（CANopen 时缺了提醒，只查 EtherCAT 时不提）；pysoem 只在 --ethercat。只加 --ethercat 时
# CANopen 依赖不作要求（README：只用一种协议时只装该协议的 requirements）。
DEPENDENCIES = (
    ("canopen", "canopen", "CANopen 协议栈", "canopen"),
    ("python-can", "can", "CAN 总线接口", "canopen"),
    ("pyserial", "serial", "SLCAN 串口适配器", "slcan"),
    ("pysoem", "pysoem", "EtherCAT 主站", "ethercat"),
)
NPCAP_QUERY = ("[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false); "
               "$s = Get-Service npcap -ErrorAction SilentlyContinue; "
               "if ($s) { [string]$s.Status } else { 'missing' }")


def item(key, name, level, detail, advice=None, required=True, command=None, **extra):
    row = {"id": key, "name": name, "level": level, "required": required, "detail": detail}
    if advice:
        row["advice"] = advice
    if command:
        row["command"] = command
    row.update(extra)
    return row


def python_info():
    return {"version": tuple(sys.version_info[:3]), "bits": struct.calcsize("P") * 8,
            "machine": platform.machine(), "executable": sys.executable}


def exists(path):
    return os.path.exists(path)


def sysctl(key):
    try:
        code, out, _ = netcheck._run(["/usr/sbin/sysctl", "-n", key], 5)
    except RuntimeError:
        return None
    return out.strip() if code == 0 else None


# ---------------------------------------------------------------- checks
def check_python(platform_name, ethercat):
    info = python_info()
    version = ".".join(map(str, info["version"]))
    rows = []
    if info["version"] < MIN_PYTHON:
        rows.append(item("python", "Python 版本与位数", "fail", f"Python {version}，{info['bits']} 位",
                         "安装 Python 3.10 或更新版本，重建虚拟环境后再安装依赖"))
    elif info["bits"] != 64:
        rows.append(item("python", "Python 版本与位数", "fail" if ethercat else "warn",
                         f"Python {version}，{info['bits']} 位",
                         "EtherCAT 需要 64 位 Python；只用 USB-CAN（ECAN 包内有 x86 DLL）或 GCAN-212 时可继续"))
    else:
        rows.append(item("python", "Python 版本与位数", "ok", f"Python {version}，64 位，{info['executable']}"))
    if platform_name == "darwin":
        hardware_arm = sysctl("hw.optional.arm64") == "1"
        translated = sysctl("sysctl.proc_translated") == "1"
        detail = f"Python 进程架构 {info['machine']}；电脑为 {'Apple 芯片' if hardware_arm else 'Intel 芯片'}"
        if translated or (hardware_arm and info["machine"] != "arm64"):
            rows.append(item("architecture", "Python 架构与系统一致", "fail", detail + "（Rosetta 转译运行）",
                             "Apple 芯片请安装原生 arm64 Python，删除旧虚拟环境后重建并重新安装依赖；"
                             "转译运行的 Python 与 arm64 依赖库混用会导入失败"))
        else:
            rows.append(item("architecture", "Python 架构与系统一致", "ok", detail + "（原生运行）"))
    return rows


def pinned_versions():
    pins = {}
    for path in (ROOT / "canopen/requirements.txt", ROOT / "ethercat/requirements.txt"):
        try:
            text = path.read_text(encoding="utf-8")
        except OSError:
            continue
        for line in text.splitlines():
            found = re.match(r"^\s*([A-Za-z0-9_.\-]+)\s*==\s*([^\s;#]+)", line)
            if found:
                pins[found[1].lower()] = found[2]
    return pins


def installed_version(dist):
    try:
        return importlib.metadata.version(dist)
    except importlib.metadata.PackageNotFoundError:
        return None


def in_virtualenv():
    """True inside a venv (or a conda environment): installing there never touches the system Python."""
    if sys.prefix != getattr(sys, "base_prefix", sys.prefix):
        return True
    conda = os.environ.get("CONDA_PREFIX")
    return bool(conda) and os.path.normcase(os.path.abspath(conda)) == os.path.normcase(os.path.abspath(sys.prefix))


def venv_python(platform_name):
    """The interpreter of the package's own .venv (README §1)."""
    if platform_name == "win32":
        return str(ROOT / ".venv" / "Scripts" / "python.exe")
    return str(ROOT / ".venv" / "bin" / "python")


def venv_create_command():
    """Create the package's .venv with the current interpreter (absolute path: works from any directory)."""
    return [sys.executable, "-m", "venv", str(ROOT / ".venv")]


def install_command(requirement, platform_name=None):
    """pip install -r <requirement>: the current interpreter inside a venv, else the package .venv's interpreter
    (never the system Python). Shared with detect (scripts/zeroerr.py) so both give the same command."""
    python = sys.executable if in_virtualenv() else venv_python(platform_name or sys.platform)
    return [python, "-m", "pip", "install", "-r", str(ROOT / requirement)]


def check_venv(platform_name, missing):
    """Not in a virtual environment: the first step is creating .venv in the package root, never a global install."""
    name = "虚拟环境"
    if in_virtualenv():
        return item("venv", name, "ok", f"当前解释器在虚拟环境中：{sys.prefix}", required=False)
    create = venv_create_command()
    advice = (f"在工具包根目录建虚拟环境（下方 command），之后一律用 {venv_python(platform_name)} 安装依赖并运行全部命令"
              "（客户确认后本人执行）；不要往系统 Python 里安装")
    if missing:
        return item("venv", name, "fail", f"当前解释器不在虚拟环境中（{sys.executable}），且缺少依赖", advice,
                    required=False, command=create)
    return item("venv", name, "warn", f"当前解释器不在虚拟环境中（{sys.executable}）；依赖已齐，可以继续",
                advice, required=False, command=create)


def module_present(module):
    try:
        return importlib.util.find_spec(module) is not None
    except (ImportError, ValueError):
        return False


def check_dependencies(ethercat, canopen=True, platform_name=None):
    pins = pinned_versions()
    requirement = ("requirements.txt" if canopen else "ethercat/requirements.txt") if ethercat \
        else "canopen/requirements.txt"
    # Absolute paths: the command works from any directory; outside a venv it installs into the package's .venv.
    install = install_command(requirement, platform_name)
    rows = []
    for dist, module, purpose, needed in DEPENDENCIES:
        required = (needed == "canopen" and canopen) or (needed == "ethercat" and ethercat)
        present = module_present(module)
        version = installed_version(dist) if present else None
        pin = pins.get(dist)
        name = f"依赖 {dist}（{purpose}）"
        if not present:
            if required:
                rows.append(item(f"dep:{dist}", name, "fail", "未安装",
                                 f"用工具包虚拟环境的 Python 安装依赖：-r {requirement}（客户确认后本人执行；"
                                 "还没有 .venv 时先按「虚拟环境」一项建好）", command=install))
            elif needed == "slcan" and canopen:
                rows.append(item(f"dep:{dist}", name, "warn", "未安装", "只用 SLCAN 串口适配器时需要；"
                                 "GCAN-212、ECAN、gs_usb 不受影响", required=False))
            elif needed == "slcan":  # --ethercat only: SLCAN is a CANopen adapter, nothing to remind
                rows.append(item(f"dep:{dist}", name, "ok", "未安装；仅 CANopen 的 SLCAN 串口适配器需要，本次只查 "
                                 "EtherCAT，不作要求", required=False))
            elif needed == "canopen":
                rows.append(item(f"dep:{dist}", name, "ok", "未安装；仅 CANopen（USB-CAN / GCAN-212）需要，本次只查 "
                                 "EtherCAT，不作要求；要用 CANopen 时安装 canopen/requirements.txt", required=False))
            else:
                rows.append(item(f"dep:{dist}", name, "ok", "未安装；仅 EtherCAT 需要，本次未加 --ethercat，不作要求",
                                 required=False))
            continue
        if pin and version and version != pin:
            rows.append(item(f"dep:{dist}", name, "warn", f"已安装 {version}，工具包按 {pin} 验证",
                             f"建议按 {requirement} 安装验证过的版本", required=required, version=version))
        else:
            rows.append(item(f"dep:{dist}", name, "ok", f"已安装 {version or '（版本未知）'}",
                             required=required, version=version))
    return rows


def check_wired(platform_name, ethercat):
    name = "有线网卡"
    try:
        interfaces = netcheck.list_interfaces(platform_name)
    except RuntimeError as exc:
        return item("wired", name, "fail" if ethercat else "warn", f"无法列出网卡：{exc}",
                    "GCAN-212 与 EtherCAT 都需要有线网口；只用 USB-CAN 可忽略", required=ethercat)
    wired = [row for row in interfaces if row["kind"] == "wired" and row["enabled"]]
    linked = [row for row in wired if row["link_up"]]
    summary = [{"name": row["name"], "index": row["index"], "status": row["status"],
                "addresses": [f"{a['address']}/{a['prefix']}" for a in row["addresses"]]} for row in wired]
    if linked:
        names = "、".join(f"{row['name']}（序号 {row['index']}）" for row in linked)
        return item("wired", name, "ok", f"已连通：{names}", required=ethercat, interfaces=summary)
    detail = "有线网卡未连通（未插网线或对端未上电）" if wired else "未识别到有线网卡"
    return item("wired", name, "fail" if ethercat else "warn", detail,
                "GCAN-212 与 EtherCAT 需要有线网口直连（笔记本可用 USB/雷电有线网卡）；只用 USB-CAN 可忽略",
                required=ethercat, interfaces=summary)


def probe_ecan_dll():
    """Import the backend by path without connecting it or changing sys.path."""
    spec = importlib.util.spec_from_file_location("_selfcheck_ecan", ROOT / "canopen/scripts/ecan_bus.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.probe_dll()


def check_ecan_dll():
    name = "ECAN SDK 与 Visual C++ 2013 运行库"
    if not module_present("can"):
        return item("ecan_dll", name, "warn", "先安装 python-can，再验证厂商 DLL 是否可加载",
                    "按依赖项提示处理后重新自检；本项未打开任何设备", required=False)
    try:
        info = probe_ecan_dll()
    except (OSError, RuntimeError, ImportError) as exc:
        return item("ecan_dll", name, "fail", str(exc),
                    getattr(exc, "advice", "按加载错误处理后重新自检；本项未打开任何设备"),
                    reason=getattr(exc, "reason", "sdk_load"),
                    url=getattr(exc, "url", "https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist"),
                    hardware_opened=False)
    return item("ecan_dll", name, "ok", f"{info['python_bits']} 位 SDK 已实际加载：{info['path']}；"
                "未打开设备，驱动和实物连接仍待联调", **info)


def check_npcap(ethercat):
    name = "Npcap 服务与 wpcap.dll（EtherCAT）"
    exe = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32", "WindowsPowerShell",
                       "v1.0", "powershell.exe")
    try:
        code, out, _ = netcheck._run([exe, "-NoProfile", "-NonInteractive", "-Command", NPCAP_QUERY], 15)
        service = (out.strip().splitlines() or ["unknown"])[-1].strip() if code == 0 else "unknown"
    except RuntimeError:
        service = "unknown"
    system32 = os.path.join(os.environ.get("SystemRoot", r"C:\Windows"), "System32")
    compat = exists(os.path.join(system32, "wpcap.dll"))
    native = exists(os.path.join(system32, "Npcap", "wpcap.dll"))
    detail = f"服务 {service}；System32\\wpcap.dll {'存在' if compat else '不存在'}"
    if service == "Running" and compat:
        return item("npcap", name, "ok", detail, required=ethercat)
    if service == "missing":
        advice = "安装 Npcap 并勾选 WinPcap API-compatible Mode（客户自行下载安装），安装后重新自检"
    elif service != "Running":
        advice = "Npcap 服务未运行：在“服务”中启动 npcap（需管理员，客户确认后本人操作）后重新自检"
    else:
        advice = ("已安装 Npcap 但未启用 WinPcap API-compatible Mode" if native else "未找到 wpcap.dll") + \
                 "：重新安装 Npcap 并勾选该选项"
    if not ethercat:
        return item("npcap", name, "ok", detail + "；仅 EtherCAT 需要，本次未加 --ethercat，不作要求",
                    required=False)
    return item("npcap", name, "fail", detail, advice, url=NPCAP_URL)


def check_bpf(ethercat):
    name = "BPF 设备读写权限（EtherCAT）"
    devices = glob.glob("/dev/bpf*")
    root = getattr(os, "geteuid", lambda: -1)() == 0
    access = root or any(os.access(path, os.R_OK | os.W_OK) for path in devices)
    detail = f"/dev/bpf* 共 {len(devices)} 个；当前用户{'可' if access else '不可'}读写"
    if access:
        return item("bpf", name, "ok", detail, required=ethercat)
    if not ethercat:
        return item("bpf", name, "ok", detail + "；仅 EtherCAT 需要，本次未加 --ethercat，不作要求", required=False)
    return item("bpf", name, "fail", detail,
                "用 sudo 和虚拟环境 Python 的绝对路径运行 detect（下方 command，密码由客户在终端输入）；sudo 下 detect "
                "给出的 connect 命令同样带 sudo，照它启动服务（服务以 root 常驻，之后普通用户命令复用）。"
                "macOS 不安装 Npcap，本工具不修改系统权限",
                command=["sudo", sys.executable, str(ROOT / "scripts" / "zeroerr.py"), "detect"])


def check_gateway(gateway, connect):
    report = netcheck.check(gateway, connect=connect)
    level = "ok" if report["status"] == "ready" else "fail"
    row = item("gateway", f"GCAN-212 直连 {report['gateway']['host']}:{report['gateway']['port']}", level,
               f"{report['status']}：{report['message']}",
               None if level == "ok" else "按 gateway_check.setup_guide 处理（客户确认后本人执行）",
               command=report.get("next_command"))
    return row, report


# ---------------------------------------------------------------- summary
def run(args, platform_name=None):
    platform_name = platform_name or netcheck.current_platform()
    canopen = not args.ethercat or bool(args.gateway)  # GCAN-212 is CANopen too
    deps = check_dependencies(args.ethercat, canopen, platform_name)
    missing = any(row["level"] == "fail" for row in deps)
    items = check_python(platform_name, args.ethercat) + [check_venv(platform_name, missing)] + deps
    items.append(check_wired(platform_name, args.ethercat))
    notes = []
    if platform_name == "win32":
        if canopen and not args.gateway:  # Windows CAN defaults to ECAN; TCP-only checks do not need this SDK.
            items.append(check_ecan_dll())
        items.append(check_npcap(args.ethercat))
    elif platform_name == "darwin":
        items.append(check_bpf(args.ethercat))
        notes.append("macOS 首次访问局域网设备（如 GCAN-212）时可能弹出“允许查找并连接本地网络上的设备”，请点允许；"
                     "拒绝后在 系统设置 → 隐私与安全性 → 本地网络 中打开所用终端。本工具只提示，不操作")
    else:
        notes.append("此版本的网卡、Npcap/BPF 检查只支持 Windows 和 macOS")
    report = {"ok": True, "verdict": "ok", "conclusion": None, "system": netcheck.system_info(platform_name),
              "options": {"gateway": args.gateway, "ethercat": args.ethercat, "connect": not args.no_connect},
              "items": items, "notes": notes, "changes_made": False}
    gateway_report = None
    if args.gateway:
        row, gateway_report = check_gateway(args.gateway, not args.no_connect)
        items.append(row)
        report["gateway_check"] = gateway_report
    verdict = max((row["level"] for row in items), key=LEVELS.__getitem__)
    failed = [row for row in items if row["level"] == "fail"]
    warned = [row for row in items if row["level"] == "warn"]
    report.update(verdict=verdict, ok=verdict != "fail")
    if failed:
        report["conclusion"] = f"{len(failed)} 项未通过：{'、'.join(row['name'] for row in failed)}；先按各项 advice 处理"
        first = next((row for row in failed if row.get("command")), None)
        if first:
            report["next_command"] = first["command"]
            report["next_command_note"] = f"处理「{first['name']}」；涉及安装或权限的命令由客户确认后本人执行"
        else:
            report["next_command"] = rerun_command(args)
            report["next_command_note"] = "处理失败项后重新自检"
    else:
        report["conclusion"] = "环境就绪" if not warned else \
            f"可以继续；注意 {len(warned)} 项提醒：{'、'.join(row['name'] for row in warned)}"
        if gateway_report:
            report["next_command"] = gateway_report["next_command"]
            report["next_command_note"] = "只接收网关状态通知，不发 CAN 帧"
        elif args.ethercat:
            report["next_command"] = netcheck.tool_command("detect")
            report["next_command_note"] = "自动发现 EtherCAT / CANopen 设备"
        elif platform_name == "darwin":
            report["next_command"] = netcheck.tool_command("gateway-check", "--gateway", netcheck.PLANNED_GATEWAY)
            report["next_command_note"] = (f"按项目约定的网关预配置地址检查；网关若仍为出厂地址，"
                                           f"改用 --gateway {netcheck.FACTORY_GATEWAY}")
        else:
            report["next_command"] = netcheck.tool_command("detect")
            report["next_command_note"] = "自动发现 CANopen / EtherCAT 设备"
    netcheck.add_command_texts(report, "next_command", platform_name)
    return report


def rerun_command(args):
    command = netcheck.tool_command("selfcheck")
    if args.gateway:
        command += ["--gateway", args.gateway]
    if args.ethercat:
        command.append("--ethercat")
    if args.no_connect:
        command.append("--no-connect")
    return command


def build_parser():
    parser = argparse.ArgumentParser(
        prog="zeroerr.py selfcheck",
        description="本机环境自检：Python 版本与架构、依赖、有线网卡、Npcap（Windows）/BPF（macOS）、"
                    "可选 GCAN-212 直连检查。只读，不安装任何东西，不改设置。")
    parser.add_argument("--gateway", type=netcheck.gateway_type,
                        help=f"同时检查 GCAN-212 直连，IPv4[:端口]，如 {netcheck.PLANNED_GATEWAY}")
    parser.add_argument("--ethercat", action="store_true", help="要用 EtherCAT：pysoem、Npcap/BPF、有线网卡改为必需")
    parser.add_argument("--no-connect", action="store_true", help="给 --gateway 时跳过 TCP 连接测试")
    return parser


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    args = build_parser().parse_args(argv)
    report = run(args)
    # ASCII only (Chinese as \uXXXX): PowerShell 5.1 / a default subprocess on code page 936 and a UTF-8
    # console read the same JSON (2026-10-22 release review).
    print(json.dumps(report, ensure_ascii=True), flush=True)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

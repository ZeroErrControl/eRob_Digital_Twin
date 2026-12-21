"""Local environment self-check (selfcheck): run this first on macOS and Windows.

Checks Python version and bitness/architecture, dependencies, wired NICs,
Npcap (Windows) or BPF permissions (macOS), and optionally runs a GCAN-212
direct-connection check (netcheck) when --gateway is provided. Each check
reports ok/warn/fail with actionable advice, followed by an overall conclusion
and suggested next command.

Read-only: never installs packages or modifies system/network settings; any
install or configuration command in the advice must be confirmed and run by
the user.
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
MIN_PYTHON = (3, 10)  # README / references/macos.md: Python 3.10 or newer
NPCAP_URL = "https://npcap.com/#download"
LEVELS = {"ok": 0, "warn": 1, "fail": 2}
# (dist_name, import_name, purpose, when_needed): canopen/python-can are required for CANopen
# (when --ethercat is not set, or when --gateway is given); pyserial is only for SLCAN
# (warned for CANopen, ignored when checking EtherCAT only); pysoem is only required with --ethercat.
# When only --ethercat is passed, CANopen dependencies are not required (README: install only the
# requirements file for the protocol you use).
DEPENDENCIES = (
    ("canopen", "canopen", "CANopen protocol stack", "canopen"),
    ("python-can", "can", "CAN bus interface", "canopen"),
    ("pyserial", "serial", "SLCAN serial adapter", "slcan"),
    ("pysoem", "pysoem", "EtherCAT master", "ethercat"),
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
        rows.append(item("python", "Python version and bitness", "fail", f"Python {version}, {info['bits']}-bit",
                         "Install Python 3.10 or newer, recreate the virtual environment, and reinstall dependencies"))
    elif info["bits"] != 64:
        rows.append(item("python", "Python version and bitness", "fail" if ethercat else "warn",
                         f"Python {version}, {info['bits']}-bit",
                         "EtherCAT requires 64-bit Python; USB-CAN (the ECAN bundle includes an x86 DLL) "
                         "or GCAN-212 can still proceed"))
    else:
        rows.append(item("python", "Python version and bitness", "ok",
                         f"Python {version}, 64-bit, {info['executable']}"))
    if platform_name == "darwin":
        hardware_arm = sysctl("hw.optional.arm64") == "1"
        translated = sysctl("sysctl.proc_translated") == "1"
        detail = f"Python process architecture {info['machine']}; host is {'Apple Silicon' if hardware_arm else 'Intel'}"
        if translated or (hardware_arm and info["machine"] != "arm64"):
            rows.append(item("architecture", "Python architecture matches host", "fail",
                             detail + " (running under Rosetta)",
                             "Install native arm64 Python on Apple Silicon, remove the old virtual environment, "
                             "recreate it, and reinstall dependencies; mixing Rosetta Python with arm64 binaries "
                             "causes import failures"))
        else:
            rows.append(item("architecture", "Python architecture matches host", "ok", detail + " (native)"))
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
    name = "Virtual environment"
    if in_virtualenv():
        return item("venv", name, "ok", f"Current interpreter is inside a virtual environment: {sys.prefix}",
                    required=False)
    create = venv_create_command()
    advice = (f"Create a virtual environment in the toolkit root (see command below), then always use "
              f"{venv_python(platform_name)} to install dependencies and run commands "
              "(confirm and run manually); do not install into the system Python")
    if missing:
        return item("venv", name, "fail",
                    f"Current interpreter is not in a virtual environment ({sys.executable}), and dependencies are missing",
                    advice, required=False, command=create)
    return item("venv", name, "warn",
                f"Current interpreter is not in a virtual environment ({sys.executable}); dependencies are present, you may continue",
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
        name = f"Dependency {dist} ({purpose})"
        if not present:
            if required:
                rows.append(item(f"dep:{dist}", name, "fail", "Not installed",
                                 f"Install dependencies with the toolkit virtual environment Python: -r {requirement} "
                                 "(confirm and run manually; create .venv first via the 'Virtual environment' item if needed)",
                                 command=install))
            elif needed == "slcan" and canopen:
                rows.append(item(f"dep:{dist}", name, "warn", "Not installed",
                                 "Only required for SLCAN serial adapters; GCAN-212, ECAN, and gs_usb are unaffected",
                                 required=False))
            elif needed == "slcan":  # --ethercat only: SLCAN is a CANopen adapter, nothing to remind
                rows.append(item(f"dep:{dist}", name, "ok",
                                 "Not installed; only needed for CANopen SLCAN serial adapters (not required for EtherCAT-only check)",
                                 required=False))
            elif needed == "canopen":
                rows.append(item(f"dep:{dist}", name, "ok",
                                 "Not installed; only needed for CANopen (USB-CAN / GCAN-212), not required for EtherCAT-only check; "
                                 "install canopen/requirements.txt when using CANopen", required=False))
            else:
                rows.append(item(f"dep:{dist}", name, "ok",
                                 "Not installed; only needed for EtherCAT (--ethercat not specified, not required)",
                                 required=False))
            continue
        if pin and version and version != pin:
            rows.append(item(f"dep:{dist}", name, "warn", f"Installed {version}; toolkit verified with {pin}",
                             f"Recommended to install the verified version from {requirement}",
                             required=required, version=version))
        else:
            rows.append(item(f"dep:{dist}", name, "ok", f"Installed {version or '(version unknown)'}",
                             required=required, version=version))
    return rows


def check_wired(platform_name, ethercat):
    name = "Wired Ethernet adapter"
    try:
        interfaces = netcheck.list_interfaces(platform_name)
    except RuntimeError as exc:
        return item("wired", name, "fail" if ethercat else "warn", f"Unable to list network adapters: {exc}",
                    "Both GCAN-212 and EtherCAT require a wired Ethernet port; ignore if using USB-CAN only",
                    required=ethercat)
    wired = [row for row in interfaces if row["kind"] == "wired" and row["enabled"]]
    linked = [row for row in wired if row["link_up"]]
    summary = [{"name": row["name"], "index": row["index"], "status": row["status"],
                "addresses": [f"{a['address']}/{a['prefix']}" for a in row["addresses"]]} for row in wired]
    if linked:
        names = ", ".join(f"{row['name']} (index {row['index']})" for row in linked)
        return item("wired", name, "ok", f"Link up: {names}", required=ethercat, interfaces=summary)
    detail = "Wired adapter link is down (cable unplugged or peer powered off)" if wired else "No wired Ethernet adapter detected"
    return item("wired", name, "fail" if ethercat else "warn", detail,
                "GCAN-212 and EtherCAT require a direct wired Ethernet connection (USB/Thunderbolt Ethernet adapter works on laptops); "
                "ignore if using USB-CAN only",
                required=ethercat, interfaces=summary)


def probe_ecan_dll():
    """Import the backend by path without connecting it or changing sys.path."""
    spec = importlib.util.spec_from_file_location("_selfcheck_ecan", ROOT / "canopen/scripts/ecan_bus.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.probe_dll()


def check_ecan_dll():
    name = "ECAN SDK and Visual C++ 2013 runtime"
    if not module_present("can"):
        return item("ecan_dll", name, "warn", "Install python-can first, then verify whether the vendor DLL can load",
                    "Re-run selfcheck after installing dependencies; no device was opened", required=False)
    try:
        info = probe_ecan_dll()
    except (OSError, RuntimeError, ImportError) as exc:
        return item("ecan_dll", name, "fail", str(exc),
                    getattr(exc, "advice", "Resolve the DLL load error and re-run selfcheck; no device was opened"),
                    reason=getattr(exc, "reason", "sdk_load"),
                    url=getattr(exc, "url", "https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist"),
                    hardware_opened=False)
    return item("ecan_dll", name, "ok", f"{info['python_bits']}-bit SDK loaded: {info['path']}; "
                "no device opened, driver and physical wiring still require live commissioning", **info)


def check_npcap(ethercat):
    name = "Npcap service and wpcap.dll (EtherCAT)"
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
    detail = f"Service {service}; System32\\wpcap.dll {'present' if compat else 'missing'}"
    if service == "Running" and compat:
        return item("npcap", name, "ok", detail, required=ethercat)
    if service == "missing":
        advice = "Install Npcap with 'WinPcap API-compatible Mode' checked (download and install manually), then re-run selfcheck"
    elif service != "Running":
        advice = "Npcap service is not running: start the 'npcap' service in Windows Services (requires administrator privileges) and re-run selfcheck"
    else:
        advice = ("Npcap is installed without 'WinPcap API-compatible Mode'" if native else "wpcap.dll not found") + \
                 ": reinstall Npcap with that option enabled"
    if not ethercat:
        return item("npcap", name, "ok", detail + "; only needed for EtherCAT (--ethercat not specified, not required)",
                    required=False)
    return item("npcap", name, "fail", detail, advice, url=NPCAP_URL)


def check_bpf(ethercat):
    name = "BPF device read/write permissions (EtherCAT)"
    devices = glob.glob("/dev/bpf*")
    root = getattr(os, "geteuid", lambda: -1)() == 0
    access = root or any(os.access(path, os.R_OK | os.W_OK) for path in devices)
    detail = f"{len(devices)} /dev/bpf* device(s); current user {'has' if access else 'lacks'} read/write access"
    if access:
        return item("bpf", name, "ok", detail, required=ethercat)
    if not ethercat:
        return item("bpf", name, "ok", detail + "; only needed for EtherCAT (--ethercat not specified, not required)",
                    required=False)
    return item("bpf", name, "fail", detail,
                "Run detect using sudo and the absolute path of the virtual environment Python (see command below; "
                "enter password interactively in the terminal). The connect command returned under sudo also includes "
                "sudo so the daemon runs as root and subsequent non-root commands reuse it. macOS does not use Npcap, "
                "and this tool never changes system permissions",
                command=["sudo", sys.executable, str(ROOT / "scripts" / "zeroerr.py"), "detect"])


def check_gateway(gateway, connect):
    report = netcheck.check(gateway, connect=connect)
    level = "ok" if report["status"] == "ready" else "fail"
    row = item("gateway", f"GCAN-212 direct link {report['gateway']['host']}:{report['gateway']['port']}", level,
               f"{report['status']}: {report['message']}",
               None if level == "ok" else "Follow gateway_check.setup_guide (confirm and execute manually)",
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
        notes.append("On first LAN access (such as GCAN-212), macOS may prompt 'Allow to find devices on local networks' - "
                     "click Allow. If previously denied, enable your terminal under System Settings -> Privacy & Security -> "
                     "Local Network. This tool only reports status and never changes settings.")
    else:
        notes.append("Network adapter and Npcap/BPF checks in this version only support Windows and macOS")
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
        report["conclusion"] = f"{len(failed)} check(s) failed: {', '.join(row['name'] for row in failed)}; follow each item's advice first"
        first = next((row for row in failed if row.get("command")), None)
        if first:
            report["next_command"] = first["command"]
            report["next_command_note"] = (f"Address '{first['name']}'; commands involving installation or elevated "
                                           "privileges must be confirmed and run manually")
        else:
            report["next_command"] = rerun_command(args)
            report["next_command_note"] = "Re-run selfcheck after resolving the failed item(s)"
    else:
        report["conclusion"] = "Environment ready" if not warned else \
            f"Ready to proceed; note {len(warned)} warning(s): {', '.join(row['name'] for row in warned)}"
        if gateway_report:
            report["next_command"] = gateway_report["next_command"]
            report["next_command_note"] = "Receive gateway status notifications only; sends no CAN frames"
        elif args.ethercat:
            report["next_command"] = netcheck.tool_command("detect")
            report["next_command_note"] = "Auto-discover EtherCAT / CANopen devices"
        elif platform_name == "darwin":
            report["next_command"] = netcheck.tool_command("gateway-check", "--gateway", netcheck.PLANNED_GATEWAY)
            report["next_command_note"] = (f"Check the project preconfigured gateway address; if the gateway is still "
                                           f"at factory defaults, use --gateway {netcheck.FACTORY_GATEWAY}")
        else:
            report["next_command"] = netcheck.tool_command("detect")
            report["next_command_note"] = "Auto-discover CANopen / EtherCAT devices"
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
        description="Local environment self-check: Python version and architecture, dependencies, wired NICs, "
                    "Npcap (Windows) / BPF (macOS), and optional GCAN-212 direct-link check. Read-only: "
                    "installs nothing and changes no settings.")
    parser.add_argument("--gateway", type=netcheck.gateway_type,
                        help=f"Also check GCAN-212 direct link, IPv4[:port], e.g. {netcheck.PLANNED_GATEWAY}")
    parser.add_argument("--ethercat", action="store_true",
                        help="Enable EtherCAT requirements: pysoem, Npcap/BPF, and wired NIC become required")
    parser.add_argument("--no-connect", action="store_true", help="Skip TCP connection test when --gateway is provided")
    return parser


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; the JSON on stdout is ASCII anyway
    args = build_parser().parse_args(argv)
    report = run(args)
    # ASCII only (non-ASCII escaped as \uXXXX): PowerShell 5.1 / a default subprocess on legacy code pages
    # and a UTF-8 console read the same JSON (2026-10-22 release review).
    print(json.dumps(report, ensure_ascii=True), flush=True)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

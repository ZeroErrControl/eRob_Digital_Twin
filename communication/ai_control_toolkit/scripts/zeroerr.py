"""Discover the connected transport, then dispatch to the bundled backend."""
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
SCRIPT = str(Path(__file__).resolve())  # next commands name this entry by absolute path: they work from any directory
ENTRIES = {
    "canopen": ROOT / "canopen/scripts/zeroerr_canopen.py",
    "ethercat": ROOT / "ethercat/scripts/zeroerr_ethercat.py",
}
NPCAP_URL = "https://npcap.com/#download"


def emit(value):
    # Pure ASCII JSON: ensures consistent parsing across Windows code page 936 and UTF-8 consoles; --output files stay UTF-8.
    print(json.dumps(value, ensure_ascii=True), flush=True)


def run_json(command, timeout=45):
    try:
        completed = subprocess.run(command, capture_output=True, encoding="utf-8",
                                   errors="replace", timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": f"Probe timed out ({timeout} s)"}
    for line in reversed(completed.stdout.splitlines()):
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            pass
    return {"ok": False, "error": (completed.stderr or completed.stdout).strip() or
            f"Command exited {completed.returncode}"}


def windows_environment():
    if sys.platform != "win32":
        return {"platform": sys.platform, "error": "Automatic discovery currently supports Windows x64 and macOS"}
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
        return {"platform": "darwin", "error": listing.stderr.strip() or "Failed to list wired network ports"}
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
        issues.append({"component": "python", "action": "Use 64-bit Python 3.10 or newer"})
    if env.get("platform") == "darwin":
        if not env.get("bpf_access"):
            issues.append({"component": "bpf_permissions",
                           "action": "Insufficient BPF permissions: run detect with sudo using the absolute path of the current virtualenv Python (command below; operator enters password). detect does not initialize the bus; starting a new connect service requires separate chain initialization approval and --allow-init (the service runs as root and subsequent non-root commands reuse it). Do not install Npcap on macOS.",
                           "command": ["sudo", sys.executable, SCRIPT, "detect"]})
    elif env.get("npcap") == "missing":
        issues.append({"component": "npcap", "action": "Install Npcap with WinPcap API-compatible Mode enabled, then re-run detect",
                       "url": NPCAP_URL})
    elif env.get("npcap") != "Running":
        issues.append({"component": "npcap", "action": "Npcap service is not running; start the service and re-run detect"})
    elif not env.get("pcap_api"):
        issues.append({"component": "npcap", "action": "Reinstall Npcap with WinPcap API-compatible Mode enabled",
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
                "action": "Install EtherCAT dependencies into the current virtual environment (-r ethercat/requirements.txt, executed by operator after approval), then re-run detect"}
    return {"component": "pysoem", "command": selfcheck.venv_create_command(), "install_command": install,
            "action": "Current interpreter is not in a virtual environment: create .venv in the toolkit root first (command), install EtherCAT dependencies using .venv Python (install_command), then re-run detect with "
                      f"{install[0]}; do not install into system Python (executed by operator after approval)"}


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
                result["initialization_notice"] = (
                    "Starting a new cyclic master with connect initializes the entire EtherCAT chain and writes communication/control states; "
                    "explicitly pass --allow-init after operator approval rather than running automatically as read-only"
                )
        else:
            result["next_command"] = selected["command_prefix"] + ["state", "read", "ProductCode", "Statusword", "ErrorCode"]
    elif len(candidates) > 1:
        result.update(status="select_device", message="Multiple devices responded; select the target actuator using the returned addresses above")
    elif issues and env.get("wired"):
        result.update(status="ethercat_setup_required",
                      message="Wired NIC is up, but the EtherCAT environment is not ready; resolve requirements and re-run detect")
    elif can.get("setup_required"):
        result.update(status="can_setup_required", message=can.get("message"))
    else:
        result.update(status="no_device", message="No actuator responded; inspect probe errors, power, and cabling (CAN scans node IDs 1-64 by default)")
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
            return {"setup_required": True, "message": "Provide --can-channel whenever --can-interface is specified"}
        backend_args = ["--interface", interface, "--channel", channel]
    else:
        configs = run_json([sys.executable, "-B", str(ENTRIES["canopen"]), "adapters"])
        if not configs.get("adapters"):
            return {"setup_required": True, "adapters": configs, "message": (
                "No USB-CAN/SLCAN/gs_usb adapter found (Windows USB-CAN uses the vendor DLL; not applicable on macOS). "
                "For a GCAN-212 gateway, run `python scripts/zeroerr.py gateway-check --gateway <gateway-IP>` first "
                "and follow the returned next_command_text (read-only by default; control requires --gcan-allow-control per command). "
                "For offline practice, use `--can-interface virtual --can-channel 1`.")}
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
        result.update(simulated=True, simulation_note="Offline virtual bus (virtual): nodes and values are simulated and do not represent physical hardware")
    else:
        result["read_only"] = True
    if can_result.get("setup_required"):
        result.update(status="can_setup_required", message=can_result.get("message"))
    elif not complete:
        result.update(status="scan_incomplete", message="Discovery did not complete cleanly; responding candidates are retained, resolve probe errors first")
    elif len(candidates) == 1:
        if simulated:
            result.update(status="ready", next_command=candidates[0]["command_prefix"] +
                          ["state", "read", "ProductCode", "Statusword", "ErrorCode"])
        else:
            result.update(status="read_only_ready",
                          next_command=candidates[0]["command_prefix"] + ["identity-state"])
    elif len(candidates) > 1:
        result.update(status="select_device", message="Multiple simulated nodes responded (simulated result); select one explicitly" if simulated
                      else "Multiple ZeroErr nodes responded; explicitly select the target node to read")
    elif simulated:
        result.update(status="no_device", message="No simulated nodes responded on the offline virtual bus (simulated result); "
                      "specify simulated nodes with --can-channel such as 1 or 1,2, or empty for an empty bus")
    else:
        result.update(status="no_joint_response",
                      message="No ZeroErr identity response received; check NIC/gateway errors, CAN1 bitrate, power, and wiring")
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
        raise ValueError("--allow-ethercat-init requires --ethercat-interface so only the approved NIC is initialized")
    if interface in ("gcan212", "virtual") and (ec_interface or allow_ec_init):
        raise ValueError("Cannot mix CAN gateway/virtual discovery with EtherCAT initialization flags; run separately")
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
                "message": "An EtherCAT service is already active on a different NIC; no initialization or other bus scan was performed",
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
        note = ("EtherCAT was not actively probed. Discovering physical slaves initializes the entire chain; "
                "confirm EtherCAT actuators are connected, select the NIC, obtain approval, then run "
                "detect --ethercat-interface <NIC> --allow-ethercat-init (never probe a GCAN-212 Ethernet link this way)")
        result["ethercat_notice"] = note
        if not result["candidates"] and not ethercat_requirements(env):
            result.update(status="ethercat_not_probed", message=note)
    return result


ENTRY_HELP = """Commands (run from toolkit root using the toolkit virtual-environment Python):
  detect                 Discover CANopen nodes or read an active EtherCAT service; new EtherCAT buses require explicit NIC + init approval
  canopen ...            CANopen entry (supports --interface virtual offline simulation and gcan212 gateway); see canopen --help
  ethercat ...           EtherCAT entry; see ethercat --help
  units ...              Convert between physical units and drive counts; see units --help
  gateway-check --gateway IP[:port]
                         GCAN-212 direct-link check: wired NIC, same-subnet IP, TCP reachability (read-only; modifies no network settings)
  selfcheck [--gateway IP[:port]] [--ethercat]
                         Host environment self-check (Python, dependencies, wired NICs, Npcap/BPF); run first on macOS/Windows

Examples:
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
            stream.reconfigure(encoding="utf-8")  # --help / argparse text; stdout JSON is pure ASCII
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
    parser = argparse.ArgumentParser(prog="zeroerr.py", description="ZeroErr CANopen / EtherCAT Public Protocol Toolkit",
                                     epilog=ENTRY_HELP, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", nargs="?", choices=["detect"], default="detect",
                        help="detect (default); see command list below for other entries")
    parser.add_argument("--can-interface", help="ecan / gcan212 (read-only by default) / virtual (offline simulation, no hardware) / "
                                                "gs_usb / slcan / pcan / kvaser, etc.")
    parser.add_argument("--can-channel", help="SLCAN serial path or gs_usb device index; IP:port for gcan212; "
                                              "simulated nodes for virtual (e.g., 1, 1,2, or empty)")
    parser.add_argument("--can-local-address", help="Local IPv4 address of the NIC wired directly to GCAN-212")
    parser.add_argument("--can-interface-index", type=int, help="Interface index of the NIC wired directly to GCAN-212")
    parser.add_argument("--can-gateway-channel", type=int, choices=(1, 2), default=1)
    parser.add_argument("--can-channels", help="Comma-separated CAN channels to scan sequentially, e.g., 0,1")
    parser.add_argument("--can-device-indices", help="Comma-separated GCAN device indices, e.g., 0,1")
    parser.add_argument("--can-candidates", help="Candidate Node IDs (default 1-64; supports 1-127)")
    parser.add_argument("--can-bitrate", type=int, help="CAN bus bitrate in bps (default 1000000)")
    parser.add_argument("--can-serial-baud", type=int, help="SLCAN serial baud rate (default 115200)")
    parser.add_argument("--ethercat-interface", help="Explicit EtherCAT NIC to initialize/probe; does not scan other wired NICs")
    parser.add_argument("--allow-ethercat-init", action="store_true",
                        help="Operator approval to initialize the entire EtherCAT chain on the specified NIC; never pass automatically for read-only requests")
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

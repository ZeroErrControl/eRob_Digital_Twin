"""Optional, bounded identity reads through one joint's two connected interfaces.

Windows ECanVCI or GCAN-212 CAN plus EtherCAT; not an EtherCAT-only identity claim. Live
CoE identity, explicit initialization permission and the operator's unique
physical connection are required. Stop the existing EtherCAT owner first.
0x100B supplies only a candidate address, confirmed by two matching replies.
"""
from pathlib import Path
import argparse
import json
import sys
import time

QUERIES = (("zeIdentity[3]", "00010003"), ("zeIdentity[4]", "00010004"),
           ("CustomArray[1]", "02010001"), ("CustomArray[2]", "02010002"),
           ("CustomArray[5]", "02010005"), ("LoadEncRes", "0082"))
VENDOR = 0x5A65726F
DEFAULT_TOOLKIT = Path(__file__).resolve().parents[2]


def check_anchor(anchor):
    if anchor.get("vendor") != VENDOR or anchor.get("hardware") != 1005:
        raise ValueError("Live CoE vendor/HW does not match the audited command table")
    if not isinstance(anchor.get("firmware"), int) or anchor["firmware"] <= 0:
        raise ValueError("No valid live CoE firmware anchor")
    candidate = anchor.get("candidate_node")
    if isinstance(candidate, bool) or not isinstance(candidate, int) or not 1 <= candidate <= 63:
        raise ValueError("0x100B did not yield a usable candidate in 1..63; no default or blind scan")
    return candidate


def read_coe(interface, connection_type, *, allow_init=False):
    values, rows = {}, []
    refs = {"vendor": (0x1018, 1, 4), "hardware": (0x1009, 0, 4), "firmware": (0x2422, 0, 4),
            "candidate_node": (0x100B, 0, 1), "statusword": (0x6041, 0, 2),
            "controlword": (0x6040, 0, 2), "error_code": (0x603F, 0, 2),
            "temperature": (0x22A2, 0, 2)}
    with connection_type(interface, allow_init=allow_init) as conn:
        if conn.count != 1:
            raise ValueError("This preflight requires exactly one EtherCAT slave")
        dev = conn.master.slaves[0]
        for name, (index, sub, width) in refs.items():
            raw = dev.sdo_read(index, sub)
            if len(raw) != width:
                raise ValueError(f"{name}: unexpected CoE byte length")
            value = int(raw.decode("ascii").strip("\0")) if name == "hardware" else int.from_bytes(raw, "little")
            values[name] = value
            rows.append({"name": name, "index": index, "subindex": sub,
                         "value": value, "raw_hex": raw.hex()})
    if values["statusword"] & 0x6F == 0x27:
        raise ValueError("Joint is enabled; this reader will not issue a disable or modify it")
    values["read_at"] = time.time()
    values["rows"] = rows
    check_anchor(values)
    return values


def read_queries(bus, message_type, anchor, *, timeout=0.5, quiet=0.1, clock=time.monotonic, evidence=None):
    node = check_anchor(anchor)
    rx, tx = 0x5C0 + node, 0x640 + node
    rows, frames, values = [], [], {}
    evidence = {} if evidence is None else evidence
    evidence.update(rows=rows, frames=frames, values=values, candidate_can_node=node,
                    correlation_limit="Replies do not echo an index; quiet boundaries cannot exclude arbitrary late replies")

    def incoming(wait):
        msg = bus.recv(wait)
        if msg is not None:
            frames.append({"direction": "rx", "can_id": msg.arbitration_id,
                           "raw_hex": bytes(msg.data).hex(), "host_monotonic_s": clock()})
        return msg

    def quiet_boundary():
        deadline = clock() + quiet
        while clock() < deadline:
            msg = incoming(min(0.02, max(0, deadline - clock())))
            if msg is not None and msg.arbitration_id == rx:
                raise ValueError("Unsolicited/stale private reply; session is tainted, no retry")

    for name, request in QUERIES:
        quiet_boundary()
        data = bytes.fromhex(request)
        # Only six immutable, audited read payloads can reach this transport.
        frames.append({"direction": "tx_attempt", "can_id": tx, "name": name,
                       "raw_hex": request, "host_monotonic_s": clock()})
        bus.send(message_type(arbitration_id=tx, data=data, is_extended_id=False))
        frames[-1]["sent"] = True
        deadline, reply = clock() + timeout, None
        while clock() < deadline:
            msg = incoming(min(0.02, max(0, deadline - clock())))
            if msg is not None and msg.arbitration_id == rx:
                reply = msg
                break
        if reply is None:
            raise TimeoutError(f"{name}: no reply at candidate node {node}; stop, no scan or retry")
        raw = bytes(reply.data)
        if (reply.is_extended_id or reply.is_remote_frame or reply.is_error_frame or reply.is_fd
                or reply.dlc != 5 or len(raw) != 5 or raw[-1] != 0x3E):
            raise ValueError(f"{name}: unsupported or malformed private reply; stop, no retry")
        value = int.from_bytes(raw[:4], "big")
        rows.append({"name": name, "value": value, "raw_hex": raw.hex(),
                     "request_hex": request, "tx_id": tx, "rx_id": rx})
        values[name] = value
        if name == "zeIdentity[3]" and value != anchor["hardware"]:
            raise ValueError("CAN hardware anchor differs from live CoE")
        if name == "zeIdentity[4]" and value != anchor["firmware"]:
            raise ValueError("CAN firmware anchor differs from live CoE")
        if value == 0:
            raise ValueError(f"{name}: zero/unknown field; no identity or scale inferred")
    quiet_boundary()
    evidence["confirmed_can_node"] = node
    return evidence


def main():
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument("--toolkit", default=str(DEFAULT_TOOLKIT), help="toolkit root; defaults to this package")
    ap.add_argument("--interface", required=True)
    ap.add_argument("--allow-init", action="store_true", required=True,
                    help="authorize EtherCAT chain enumeration; ECan also initializes its USB-CAN adapter")
    ap.add_argument("--unique-same-joint-confirmed", action="store_true", required=True)
    ap.add_argument("--can-interface", choices=("ecan", "gcan212"), default="ecan")
    ap.add_argument("--device-type", type=int, default=4)
    ap.add_argument("--channel", type=int, choices=[0, 1], default=0, help="ECan USB-CAN channel")
    ap.add_argument("--gateway", help="GCAN-212 IPv4:TCP-port; requires --can-interface gcan212")
    ap.add_argument("--gateway-channel", type=int, choices=(1, 2), default=1)
    ap.add_argument("--local-address", default="auto", help="GCAN source IPv4 or auto")
    ap.add_argument("--interface-index", type=int, help="GCAN source NIC index, separate from EtherCAT --interface")
    ap.add_argument("--service-port", type=int, default=8792, help="port used by the existing EtherCAT owner")
    ap.add_argument("--ready", help="optional new readiness file; requires --continue-file")
    ap.add_argument("--continue-file", help="optional new operator power-confirmation file; requires --ready")
    ap.add_argument("--output", required=True)
    args = ap.parse_args()
    if args.can_interface == "gcan212" and not args.gateway:
        ap.error("--can-interface gcan212 requires --gateway IPv4:TCP-port")
    if args.can_interface != "gcan212" and args.gateway:
        ap.error("--gateway requires --can-interface gcan212")
    if bool(args.ready) != bool(args.continue_file):
        ap.error("--ready and --continue-file must be supplied together")
    if not 1 <= args.service_port <= 65535:
        ap.error("--service-port must be in 1..65535")
    paths = [Path(p).resolve() for p in (args.continue_file, args.ready, args.output) if p]
    if len(set(paths)) != len(paths):
        ap.error("Evidence and trigger paths must be different")
    if any(p.exists() for p in paths):
        raise ValueError("Evidence/trigger paths already exist; use new paths")
    kit = Path(args.toolkit).resolve()
    sys.path[:0] = [str(kit / "canopen/scripts"), str(kit / "ethercat/scripts")]
    import can
    from legacy_identity_decoder import decode_identity
    from zeroerr_ethercat import Connection
    from ethercat_runtime import service_available
    result = {"ok": False, "scope": "single_joint_dual_interface_read_only_identity",
              "motion_commands_sent": 0, "enable_commands_sent": 0, "parameter_writes": 0,
              "reset_commands_sent": 0, "started_at": time.time(),
              "CanSource": {"interface": "ecan", "device_type": args.device_type, "device_index": 0,
                            "channel": args.channel, "bitrate": 1000000},
              "ethercat_interface": args.interface, "service_port": args.service_port,
              "unique_same_joint_confirmed": args.unique_same_joint_confirmed,
              "allow_init": args.allow_init,
              "parameter_sources": {
                  "full_joint_model": {"transport": "CAN manufacturer read", "fields": ["CustomArray[2]", "CustomArray[5]"],
                                       "decoder": "legacy_identity_decoder; eTuner V13.80 layout"},
                  "serial_number": {"transport": "CAN manufacturer read", "fields": ["CustomArray[1]", "CustomArray[2]"],
                                    "decoder": "legacy_identity_decoder; eTuner V13.80 layout"},
                  "load_encoder_counts_per_rev": {"transport": "CAN manufacturer read", "field": "LoadEncRes",
                                                  "request_hex": "0082", "unit": "count/output revolution"}},
              "initialization_scope": "USB-CAN adapter InitCAN/StartCAN; EtherCAT config_init enumeration includes station-address/AL initialization, no OP/PDO configuration"}
    if args.can_interface == "gcan212":
        result["CanSource"] = {"interface": "gcan212", "endpoint": args.gateway,
                               "gateway_channel": args.gateway_channel, "bitrate": None,
                               "bitrate_source": "not_read_from_gateway", "bitrate_written": False,
                               "gateway_configuration_changed": False}
        result["initialization_scope"] = ("GCAN TCP connection only; gateway/CAN configuration unchanged. "
                                          "EtherCAT config_init enumeration includes station-address/AL initialization, "
                                          "no OP/PDO configuration")
    bus = None
    try:
        if service_available(args.service_port):
            raise RuntimeError("EtherCAT owner is still running; do not open another master")
        if args.can_interface == "gcan212":
            from gcan212_bus import GCan212Bus
            from zeroerr_canopen import gcan_binding
            binding = gcan_binding(args, args.gateway)
            result["CanSource"]["binding"] = binding
            bus = GCan212Bus(channel=args.gateway, local_address=binding["local_address"],
                            interface_index=binding["interface_index"], gateway_channel=args.gateway_channel,
                            allow_control=False)
        else:
            from ecan_bus import ECanBus
            bus = ECanBus(channel=args.channel, device_type=args.device_type)
        if args.ready:
            with Path(args.ready).open("x", encoding="utf-8") as ready:
                json.dump({"can_rx_ready": True, "transmitted": 0}, ready)
            print(json.dumps({"can_rx_ready": True, "waiting_for_power_confirmation": True}), flush=True)
            deadline = time.monotonic() + 300
            while not Path(args.continue_file).exists():
                if time.monotonic() > deadline:
                    raise TimeoutError("No operator power confirmation within 300 s")
                bus.recv(0.02)  # receive/ACK readiness before joint power; no transmit calls
        if service_available(args.service_port):
            raise RuntimeError("EtherCAT owner started while waiting; do not open another master")
        anchor = read_coe(args.interface, Connection, allow_init=args.allow_init)
        result["coe_anchor"] = anchor
        readback = result["can_read"] = {}
        if args.can_interface == "gcan212":
            bus.begin_auxiliary_identity(check_anchor(anchor))
            try:
                read_queries(bus, can.Message, anchor, evidence=readback)
            finally:
                bus.finish_vendor_identity()
        else:
            read_queries(bus, can.Message, anchor, evidence=readback)
        result.update(readback)
        result["CanSource"]["confirmed_node"] = readback["confirmed_can_node"]
        vals = readback["values"]
        decoded = decode_identity({i: vals[f"CustomArray[{i}]"] for i in [1, 2, 5]})
        result["decoded"] = decoded
        result["load_encoder_counts_per_rev"] = vals["LoadEncRes"]
        result["full_joint_model"] = decoded["model"]["value"]
        result["serial_number"] = decoded["serial_number"]["value"]
        result["ok"] = bool(result["full_joint_model"] and result["serial_number"])
        result["scale_scope"] = ("Actual CAN LoadEncRes. eRob V3.44 sections 9.1-9.2 define EtherCAT/CANopen "
                                 "0x6064 = turns * output resolution + single-turn position. "
                                 "Use this read value for count/angle conversion, without a reduction ratio; "
                                 "not an independent angular accuracy calibration.")
    except BaseException as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
        if getattr(exc, "context", None):
            result["transport_error_context"] = exc.context
    finally:
        if bus is not None:
            if args.can_interface == "gcan212":
                result["gateway"] = bus.diagnostics()
            try:
                bus.shutdown()
            except BaseException as exc:
                result.update(ok=False, cleanup_error=f"{type(exc).__name__}: {exc}")
        result["finished_at"] = time.time()
        with Path(args.output).open("x", encoding="utf-8") as output:
            output.write(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
        print(json.dumps(result, ensure_ascii=True), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

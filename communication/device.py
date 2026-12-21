"""Read position, velocity, current and drive status via CANopen or EtherCAT for the product desktop."""
from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
from .fault_lookup import explain_drive


REFERENCE = Path(__file__).parent / "reference"
# (index, number of bytes, signed, unit); values are kept in the drive's units.
CIA_CHANNELS = {
    "Statusword": (0x6041, 2, False, "bit mask"),
    "ModeDisplay": (0x6061, 1, True, "CiA402 mode"),
    "Pos": (0x6064, 4, True, "user count"),
    "SpdActual": (0x606C, 4, True, "user count/s"),
    "CurrentActual": (0x6078, 2, True, "‰ rated current"),
    "ErrorCode": (0x603F, 2, False, "drive code"),
}


def _cia_status(upload):
    def value(index, sub, size, signed=False):
        data = bytes(upload(index, sub))
        if len(data) != size:
            raise ValueError(f"Expected {size} bytes for {index:#06x}:{sub}, received {len(data)} bytes")
        return int.from_bytes(data, "little", signed=signed)

    channels = {key: value(index, 0, size, signed)
                for key, (index, size, signed, unit) in CIA_CHANNELS.items()}
    units = {key: entry[3] for key, entry in CIA_CHANNELS.items()}
    return channels, units


def read_status(protocol, node, *, channel=0, interface=None, device_index=0):
    """Collect sequential live readings via CANopen or EtherCAT. EtherCAT discovery must own an idle interface."""
    if protocol not in {"canopen", "ethercat"}:
        raise ValueError("Protocol must be 'canopen' or 'ethercat'")
    node = int(node)
    if node < 1 or (protocol != "ethercat" and node > 127):
        raise ValueError("CANopen node ID must be 1..127; EtherCAT slave position starts at 1 in physical order")
    if protocol == "ethercat":
        import pysoem

        if not interface:
            raise ValueError("EtherCAT requires the Npcap device name of an idle network interface")
        master = pysoem.Master()
        master.open(interface)
        try:
            count = master.config_init()
            if node > count:
                raise ValueError(f"Found {count} slave(s) on the network interface; verify physical slave position {node}")
            channels, units = _cia_status(master.slaves[node - 1].sdo_read)
        finally:
            master.close()
    else:
        import canopen
        from .transport.ecan_bus import ECanBus

        with ECanBus(channel=channel, device_index=device_index) as bus:
            network = canopen.Network(bus)
            remote = network.add_node(node, str(REFERENCE / "ZeroErr Driver_V1.5.eds"))
            network.connect()
            try:
                channels, units = _cia_status(remote.sdo.upload)
            finally:
                # The outer context owns the adapter; stop network receive before closing it.
                network.disconnect()
    return {"protocol": protocol, "node": node, "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "channels": channels, "units": units, "error_description": explain_drive(channels["ErrorCode"]),
            "sampled_together": False}

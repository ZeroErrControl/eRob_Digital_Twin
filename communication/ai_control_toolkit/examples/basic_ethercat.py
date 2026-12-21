"""Read identity and state through an existing EtherCAT service; no motion."""
import argparse
from pathlib import Path
import subprocess
import sys

ENTRY = Path(__file__).resolve().parents[1] / "scripts/zeroerr.py"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", required=True, help="macOS enX or Windows NIC GUID/NPF name")
    parser.add_argument("--slave", type=int, default=1)
    parser.add_argument("--port", type=int, default=8792)
    args = parser.parse_args(argv)
    prefix = [sys.executable, "-B", str(ENTRY), "ethercat", "--interface", args.interface,
              "--slave", str(args.slave), "--port", str(args.port)]
    # status requires the service. Do not open a second master for this example.
    result = subprocess.run([*prefix, "status"])
    if result.returncode:
        return result.returncode
    return subprocess.run([*prefix, "state", "read", "DeviceName", "VendorId", "ProductCode",
                           "Statusword", "ErrorCode", "Pos", "SpdActual", "RatedCurrent"]).returncode


if __name__ == "__main__":
    raise SystemExit(main())

"""Basic CANopen example: identity/status reads, no motion."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "canopen/scripts"))
from zeroerr_canopen import Session, emit, parser


def main():
    args = parser().parse_args([*sys.argv[1:], "state", "read", "VendorId", "ProductCode", "Statusword", "Pos", "SpdActual"])
    if not args.can_id or not 1 <= args.can_id <= 127:
        raise ValueError("Specify --can-id in range 1-127")
    session = Session(args)
    try:
        emit({"can_id": args.can_id, "values": {name: session.read(name) for name in args.items}})
    finally:
        session.close()


if __name__ == "__main__":
    main()

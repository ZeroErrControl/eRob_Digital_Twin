"""python examples/basic_communication.py --interface '{NIC-GUID}' --speed 10000"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
ENTRY = ROOT / "scripts/zeroerr_ethercat.py"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interface", required=True)
    parser.add_argument("--slave", type=int, default=1)
    parser.add_argument("--speed", type=int, default=10000)
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--output", default=str(ROOT / "results/example.csv"))
    args = parser.parse_args()

    def command(*arguments):
        result = subprocess.run([sys.executable, "-B", str(ENTRY), "--slave", str(args.slave),
                                 *arguments], check=True, capture_output=True, encoding="utf-8")
        print(result.stdout, end="")
        return json.loads(result.stdout)

    command("--interface", args.interface, "connect")
    try:
        command("state", "read", "FirmwareVersion", "Pos", "RatedCurrent")
        command("motion", "velocity", "--speed", str(args.speed))
        command("capture", "--seconds", str(args.seconds), "--output", args.output)
        command("status")  # 采集结束后仍保持速度目标
    finally:
        command("close")  # 本示例在所有演示步骤完成后明确结束运动与连接


if __name__ == "__main__":
    main()

"""Run one PID tuning step test."""

from __future__ import annotations

import json
import sys
from pathlib import Path

try:
    import serial
except ImportError as exc:
    raise SystemExit("Missing dependency: install pyserial first") from exc

from test_runner import run_step_test


def main() -> int:
    root_dir = Path(__file__).resolve().parent
    config_path = root_dir / "config.json"
    with config_path.open("r", encoding="utf-8") as config_file:
        config = json.load(config_file)

    serial_config = config["serial"]
    try:
        with serial.Serial(
            port=serial_config["port"],
            baudrate=int(serial_config["baudrate"]),
            timeout=float(serial_config["timeout_s"]),
        ) as serial_port:
            run_dir = run_step_test(serial_port, config, root_dir)
    except serial.SerialException as exc:
        raise SystemExit(
            f"Open serial port {serial_config['port']} failed: {exc}\n"
            "Close serial tools using this port, then retry."
        )

    print(f"saved run: {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

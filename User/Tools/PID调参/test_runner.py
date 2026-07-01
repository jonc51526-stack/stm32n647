"""Single-run step test orchestration."""

from __future__ import annotations

import csv
import json
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from packet_client import PacketClient
from serial_capture import SerialCapture
from telemetry_parser import detect_seq_gaps, phase_from_target


def make_run_dir(base_dir: Path) -> Path:
    """Create a timestamped run directory."""
    stamp = datetime.now().strftime("run_%Y%m%d_%H%M%S")
    run_dir = base_dir / stamp
    run_dir.mkdir(parents=True, exist_ok=False)
    return run_dir


def run_step_test(serial_port, config: dict[str, Any], root_dir: Path) -> Path:
    """Run one 0/+omega/0/-omega/0 step test and save captured data."""
    runs_dir = root_dir / config["output"]["runs_dir"]
    run_dir = make_run_dir(runs_dir)

    client = PacketClient(serial_port)
    capture = SerialCapture(serial_port, run_dir)

    target = float(config["test"]["target_omega"])
    stop_s = float(config["test"]["stop_s"])
    step_s = float(config["test"]["step_s"])
    tail_s = float(config["test"]["tail_s"])

    capture.start()
    time.sleep(0.2)

    try:
        client.send_tune_reset()
        time.sleep(0.1)
        client.send_tune_stream(True)
        time.sleep(0.1)

        for pid in config["pid"]:
            client.send_set_pid(
                int(pid["motor_id"]),
                float(pid["kp"]),
                float(pid["ki"]),
                float(pid["kd"]),
            )
            time.sleep(0.03)

        client.stop()
        time.sleep(stop_s)
        client.send_motor(target, target, target, target)
        time.sleep(step_s)
        client.stop()
        time.sleep(stop_s)
        client.send_motor(-target, -target, -target, -target)
        time.sleep(step_s)
        client.stop()
        time.sleep(tail_s)
    finally:
        try:
            client.stop()
            time.sleep(0.05)
            client.send_tune_stream(False)
        finally:
            time.sleep(0.2)
            capture.stop()

    _write_telemetry_csv(run_dir, capture.samples)
    _write_events_csv(run_dir, capture.events)
    _write_manifest(run_dir, config, capture.samples)
    return run_dir


def _write_telemetry_csv(run_dir: Path, samples) -> None:
    with (run_dir / "telemetry.csv").open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(
            [
                "seq",
                "ms",
                "motor_id",
                "target_omega",
                "current_omega",
                "pwm",
                "delta_count",
                "phase",
            ]
        )
        for sample in samples:
            writer.writerow(
                [
                    sample.seq,
                    sample.ms,
                    sample.motor_id,
                    f"{sample.target_omega:.6f}",
                    f"{sample.current_omega:.6f}",
                    sample.pwm,
                    sample.delta_count,
                    phase_from_target(sample.target_omega),
                ]
            )


def _write_events_csv(run_dir: Path, events) -> None:
    with (run_dir / "events.csv").open("w", newline="", encoding="utf-8") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["ms", "event", "args"])
        for event in events:
            writer.writerow([event.ms, event.name, ",".join(event.args)])


def _write_manifest(run_dir: Path, config: dict[str, Any], samples) -> None:
    summary = {
        "config": config,
        "sample_rows": len(samples),
        "pt_frames": len(samples) // 4,
        "seq_gaps": detect_seq_gaps(samples),
    }
    with (run_dir / "manifest.json").open("w", encoding="utf-8") as json_file:
        json.dump(summary, json_file, ensure_ascii=False, indent=2)

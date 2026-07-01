"""Threaded serial capture for PID tuning telemetry."""

from __future__ import annotations

import threading
import time
from pathlib import Path

from telemetry_parser import EventLine, TelemetrySample, parse_ev_line, parse_pt_line


class SerialCapture:
    """Continuously capture raw serial lines and parse PT/EV records."""

    def __init__(self, serial_port, run_dir: Path):
        self._serial = serial_port
        self._run_dir = run_dir
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self.samples: list[TelemetrySample] = []
        self.events: list[EventLine] = []

    def start(self) -> None:
        """Start the reader thread."""
        self._run_dir.mkdir(parents=True, exist_ok=True)
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._read_loop, name="serial-capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stop the reader thread."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def _read_loop(self) -> None:
        raw_path = self._run_dir / "raw.txt"
        line_buffer = bytearray()
        with raw_path.open("a", encoding="utf-8", errors="replace", newline="") as raw_file:
            while not self._stop_event.is_set():
                waiting = self._serial.in_waiting
                raw = self._serial.read(waiting if waiting > 0 else 1)
                if not raw:
                    time.sleep(0.001)
                    continue

                line_buffer.extend(raw)
                while b"\n" in line_buffer:
                    line_raw, _, remaining = line_buffer.partition(b"\n")
                    line_buffer = bytearray(remaining)
                    self._handle_line(line_raw, raw_file)

            if line_buffer:
                self._handle_line(bytes(line_buffer), raw_file)

    def _handle_line(self, line_raw: bytes, raw_file) -> None:
        """Save and parse one received telemetry line."""
        line = line_raw.decode("utf-8", errors="replace").strip()
        if not line:
            return

        raw_file.write(line + "\n")
        raw_file.flush()

        pt_samples = parse_pt_line(line)
        if pt_samples is not None:
            self.samples.extend(pt_samples)
            return

        event = parse_ev_line(line)
        if event is not None:
            self.events.append(event)

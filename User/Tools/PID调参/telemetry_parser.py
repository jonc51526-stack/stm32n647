"""Parsers for PID tuning printf telemetry lines."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Optional


@dataclass(frozen=True)
class TelemetrySample:
    """One expanded motor sample parsed from a PT line."""

    seq: int
    ms: int
    motor_id: int
    target_omega: float
    current_omega: float
    pwm: int
    delta_count: int


@dataclass(frozen=True)
class EventLine:
    """One EV line emitted by the MCU."""

    ms: int
    name: str
    args: tuple[str, ...]


def parse_pt_line(line: str) -> Optional[list[TelemetrySample]]:
    """Parse one compact PT line into four motor samples."""
    parts = line.strip().split(",")
    if len(parts) != 19 or parts[0] != "PT":
        return None

    try:
        seq = int(parts[1])
        ms = int(parts[2])
        values = [int(value) for value in parts[3:]]
    except ValueError:
        return None

    samples: list[TelemetrySample] = []
    for motor_id in range(4):
        base = motor_id * 4
        samples.append(
            TelemetrySample(
                seq=seq,
                ms=ms,
                motor_id=motor_id,
                target_omega=values[base] / 1000.0,
                current_omega=values[base + 1] / 1000.0,
                pwm=values[base + 2],
                delta_count=values[base + 3],
            )
        )
    return samples


def parse_ev_line(line: str) -> Optional[EventLine]:
    """Parse one EV line."""
    parts = line.strip().split(",")
    if len(parts) < 3 or parts[0] != "EV":
        return None

    try:
        ms = int(parts[1])
    except ValueError:
        return None

    return EventLine(ms=ms, name=parts[2], args=tuple(parts[3:]))


def phase_from_target(target_omega: float, deadband: float = 1e-3) -> str:
    """Classify a sample phase from target_omega."""
    if target_omega > deadband:
        return "forward"
    if target_omega < -deadband:
        return "reverse"
    return "stop"


def detect_seq_gaps(lines: Iterable[TelemetrySample]) -> list[tuple[int, int]]:
    """Return detected sequence gaps as (previous_seq, current_seq)."""
    gaps: list[tuple[int, int]] = []
    last_seq: Optional[int] = None

    for sample in lines:
        if sample.motor_id != 0:
            continue
        if last_seq is not None and sample.seq != last_seq + 1:
            gaps.append((last_seq, sample.seq))
        last_seq = sample.seq

    return gaps

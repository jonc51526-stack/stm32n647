"""Packet sender for the STM32 chassis PID tuning tool."""

from __future__ import annotations

import struct
from enum import IntEnum
from typing import Iterable


class PacketCmd(IntEnum):
    """Command ids must match User/Protocol/packet_protocol.h."""

    HEAD = 0x00
    MOTOR = 0x01
    STEPPER = 0x02
    SET_PID = 0x03
    BUS_SERVO = 0x04
    TUNE_STREAM = 0x05
    TUNE_RESET = 0x06


def build_frame(cmd: int, payload: bytes = b"") -> bytes:
    """Build an AA BB packet_protocol frame."""
    if len(payload) > 255:
        raise ValueError("packet payload must be <= 255 bytes")

    header = bytes((0xAA, 0xBB, int(cmd) & 0xFF, len(payload) & 0xFF))
    checksum = (sum(header) + sum(payload)) & 0xFF
    return header + payload + bytes((checksum,))


def pack_float_array(values: Iterable[float]) -> bytes:
    """Pack float values as little-endian float32."""
    values = tuple(float(value) for value in values)
    return struct.pack("<" + "f" * len(values), *values)


class PacketClient:
    """Small wrapper around a pyserial Serial object."""

    def __init__(self, serial_port):
        self._serial = serial_port

    def send_motor(self, omega0: float, omega1: float, omega2: float, omega3: float) -> None:
        """Send four wheel target_omega values."""
        self._write(PacketCmd.MOTOR, pack_float_array((omega0, omega1, omega2, omega3)))

    def send_set_pid(self, motor_id: int, kp: float, ki: float, kd: float) -> None:
        """Send one motor PID parameter group: motor_id, Kp, Ki, Kd."""
        self._write(PacketCmd.SET_PID, pack_float_array((float(motor_id), kp, ki, kd)))

    def send_tune_stream(self, enabled: bool) -> None:
        """Enable or disable MCU printf telemetry stream."""
        self._write(PacketCmd.TUNE_STREAM, bytes((1 if enabled else 0,)))

    def send_tune_reset(self) -> None:
        """Reset tune stream sequence and request chassis stop."""
        self._write(PacketCmd.TUNE_RESET)

    def stop(self) -> None:
        """Send zero speed to all four motors."""
        self.send_motor(0.0, 0.0, 0.0, 0.0)

    def _write(self, cmd: PacketCmd, payload: bytes = b"") -> None:
        self._serial.write(build_frame(cmd, payload))
        self._serial.flush()

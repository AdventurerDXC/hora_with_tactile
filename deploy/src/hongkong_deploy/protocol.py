"""Wire codecs verified against the PC_monitor reference."""

from binascii import crc_hqx
from dataclasses import dataclass
from enum import IntEnum
import math
import struct
from time import monotonic
from typing import Tuple

MOTOR_COUNT = 17
BROADCAST = 0xFF
ENABLED, CALIBRATING, ZERO_VALID = 1, 2, 4


class Command(IntEnum):
    POSITION = 2
    ZERO = 5
    ENABLE = 6
    DISABLE = 7


def crc16(data):
    return crc_hqx(data, 0xFFFF)


def encode_motor_command(motor_id, command, sequence, value=0.0):
    command = Command(command)
    if not (0 <= motor_id < MOTOR_COUNT or motor_id == BROADCAST and command == Command.DISABLE):
        raise ValueError("invalid motor ID for command")
    if not 0 <= sequence <= 255 or not math.isfinite(value):
        raise ValueError("invalid sequence or non-finite value")
    if command != Command.POSITION and value != 0:
        raise ValueError("non-position commands require a zero parameter")
    payload = struct.pack("<BBBBf", 0xA5, motor_id, command, sequence, value)
    return payload + struct.pack("<H", crc16(payload))


@dataclass(frozen=True)
class MotorResponse:
    motor_id: int
    sequence: int
    position_q15: int
    bus_voltage: float
    temperature: float
    status: int
    received_at: float

    @property
    def position_degrees(self):
        return self.position_q15 * (180.0 / 32768.0)


@dataclass(frozen=True)
class TactileFrame:
    board_id: int
    counter: int
    adc: Tuple[int, ...]
    received_at: float


class StreamParser:
    def __init__(self):
        self.buffer = bytearray()
        self.motor_frames = self.tactile_frames = 0
        self.motor_errors = self.tactile_errors = self.discarded_bytes = 0

    def feed(self, data, received_at=None):
        stamp = monotonic() if received_at is None else received_at
        self.buffer.extend(data)
        cursor = 0
        frames = []
        while cursor < len(self.buffer):
            sof = self.buffer[cursor]
            remaining = len(self.buffer) - cursor
            if sof == 0xFF:
                if remaining < 2:
                    break
                if self.buffer[cursor + 1] == 0x66:
                    if remaining < 79:
                        break
                    frame = self.buffer[cursor:cursor+79]
                    if sum(frame[:77]) & 0xFFFF == int.from_bytes(frame[77:], "big"):
                        counter, *adc = struct.unpack_from(">37H", frame, 3)
                        frames.append(TactileFrame(frame[2], counter, tuple(adc), stamp))
                        self.tactile_frames += 1
                        cursor += 79
                        continue
                    self.tactile_errors += 1
            elif sof == 0x5A:
                if remaining < 2:
                    break
                if self.buffer[cursor + 1] < MOTOR_COUNT:
                    if remaining < 16:
                        break
                    frame = self.buffer[cursor:cursor+16]
                    _, motor, seq, position, volts, temp, status, crc = struct.unpack("<BBBhffBH", frame)
                    if crc16(frame[:14]) == crc and math.isfinite(volts) and math.isfinite(temp):
                        frames.append(MotorResponse(motor, seq, position, volts, temp, status, stamp))
                        self.motor_frames += 1
                        cursor += 16
                        continue
                self.motor_errors += 1
            self.discarded_bytes += 1
            cursor += 1
        del self.buffer[:cursor]
        return frames

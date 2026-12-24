"""Feedback checks shared by staging, policy control and offline tests."""

from math import isfinite
from time import monotonic

from .joints import TRAIN_LOWER, TRAIN_UPPER
from .protocol import CALIBRATING, ENABLED, ZERO_VALID


class Fault(RuntimeError):
    pass


def driver_status(frame, enabled, *, zero_valid=True):
    status = frame.status
    if (status & ~(ENABLED | CALIBRATING | ZERO_VALID)
            or bool(status & ENABLED) != enabled or status & CALIBRATING
            or (zero_valid and not status & ZERO_VALID)):
        raise Fault(f"motor {frame.motor_id} has unexpected status 0x{status:02x}")


def check_feedback_angle(motor, axis, q, *, policy_range=False):
    lower, upper = axis.feedback_limits
    if policy_range:
        lower = max(lower, TRAIN_LOWER[motor] - axis.feedback_margin)
        upper = min(upper, TRAIN_UPPER[motor] + axis.feedback_margin)
    if not lower <= q <= upper:
        raise Fault(f"motor {motor} feedback {q:.6f} rad outside [{lower:.6f}, {upper:.6f}] rad")


def measure(round_data, hardware, *, enabled, previous=None, target=None, policy_range=False, now=None):
    now = monotonic() if now is None else now
    frames = round_data.responses
    if tuple(f.motor_id for f in frames) != tuple(range(17)):
        raise Fault("incomplete or misordered motor snapshot")
    stamps = [f.received_at for f in frames]
    if any(not isfinite(stamp) or stamp > now for stamp in stamps):
        raise Fault(f"round {round_data.number}: invalid motor feedback timestamps")
    oldest = min(frames, key=lambda f: f.received_at)
    age = now - oldest.received_at
    span = max(stamps) - oldest.received_at
    if age > hardware.feedback_age:
        raise Fault(f"round {round_data.number}: motor {oldest.motor_id} feedback age {age * 1000:.1f} ms "
                    f"exceeds {hardware.feedback_age * 1000:g} ms (axis span {span * 1000:.1f} ms)")
    if span > hardware.feedback_span:
        raise Fault(f"round {round_data.number}: motor feedback span {span * 1000:.1f} ms "
                    f"exceeds {hardware.feedback_span * 1000:g} ms")
    measured = []
    for i, (frame, axis) in enumerate(zip(frames, hardware.axes)):
        driver_status(frame, enabled)
        if not hardware.voltage[0] <= frame.bus_voltage <= hardware.voltage[1]:
            raise Fault(f"motor {i} voltage out of limits")
        if not hardware.temperature[0] <= frame.temperature <= hardware.temperature[1]:
            raise Fault(f"motor {i} temperature out of limits")
        q = axis.measure(frame.position_degrees, None if previous is None else previous[i])
        check_feedback_angle(i, axis, q, policy_range=policy_range)
        if previous is not None and abs(q - previous[i]) > axis.max_tracking:
            raise Fault(f"motor {i} feedback jump")
        if target is not None and abs(q - target[i]) > axis.max_tracking:
            raise Fault(f"motor {i} exceeded tracking error limit")
        measured.append(q)
    return tuple(measured)

"""Policy orchestration and deliberately separate commissioning operations."""

from itertools import chain, repeat
from math import degrees
from time import monotonic, sleep

from .commands import (
    initial_position_target,
    limit_target,
    policy_target,
    positions,
    pregrasp_trajectory,
)
from .joints import JOINT_NAMES
from .observations import History, PERIOD
from .protocol import Command, ENABLED, MOTOR_COUNT
from .safety import Fault, driver_status, measure
from .state import Round
from .transport import TransportError


def disabled_probe(link, *, slot, timeout, zero_valid=False):
    """Explicitly disable and collect one echoed status from each motor."""
    start = monotonic()
    responses = []
    for motor in range(17):
        try:
            result = link.exchange(((motor, Command.DISABLE, 0.),), timeout)
        except TransportError as exc:
            raise TransportError(f"DISARMED: motor {motor} DISABLE query ({timeout * 1000:g} ms): {exc}") from exc
        driver_status(result.responses[0], False, zero_valid=zero_valid)
        responses.append(result.responses[0])
        sleep(max(0., result.sent_at + slot - monotonic()))
    return Round(result.number, start, result.written_at, tuple(responses))


def calibrate_zero(link, motor, *, slot, timeout):
    disabled_probe(link, slot=slot, timeout=timeout)
    sleep(.1)
    link.exchange(((motor, Command.ZERO, 0.),), timeout)
    sleep(.05)
    until = monotonic() + .35
    while monotonic() < until:
        result = link.exchange(((motor, Command.DISABLE, 0.),), min(timeout, until - monotonic()))
        try:
            driver_status(result.responses[0], False)
        except Fault:
            sleep(slot)
        else:
            return result.responses[0]
    raise Fault(f"motor {motor} did not report disabled with a valid zero")


def _tick(deadline, hardware):
    sleep(max(0., deadline - monotonic()))
    if monotonic() - deadline > hardware.tick_lateness:
        raise Fault("control deadline missed")
    return deadline + PERIOD


def _position_round(link, hardware, target, measured, deadline):
    timeout = min(hardware.response_timeout, deadline - monotonic())
    replies = link.exchange(positions(target, hardware.axes), timeout)
    next_measured = measure(replies, hardware, enabled=True, previous=measured,
                            target=target, policy_range=True)
    return next_measured, replies


def _latest_snapshot(link, write):
    if link.error is not None:
        raise TransportError(f"serial telemetry stopped: {link.error}") from link.error
    frames, _ = link.telemetry()
    return Round(write.number, write.sent_at, write.written_at, frames)


def _startup_state(link, hardware, command, *, previous=None):
    enabled = command == Command.ENABLE
    write = link.write_commands(((i, command, 0.) for i in range(MOTOR_COUNT)),
                                hardware.write_timeout, slot=hardware.tx_delay)
    deadline = write.written_at + hardware.startup_feedback_timeout
    while True:
        snapshot = _latest_snapshot(link, write)
        now = monotonic()
        fresh = {f.motor_id: f for f in snapshot.responses
                 if f.received_at >= max(write.motor_sent_at[f.motor_id], now - hardware.feedback_age)}
        missing = sorted(write.motor_sent_at.keys() - fresh.keys())
        pending = [motor for motor, frame in fresh.items() if bool(frame.status & ENABLED) != enabled]
        if not missing and not pending:
            span = max(f.received_at for f in fresh.values()) - min(f.received_at for f in fresh.values())
            if span <= hardware.feedback_span:
                return measure(snapshot, hardware, enabled=enabled, previous=previous, now=now)
            detail = f"telemetry span {span * 1000:.1f} ms exceeds {hardware.feedback_span * 1000:g} ms"
        else:
            detail = f"missing fresh telemetry for motors {missing}, unexpected enable state for motors {pending}"
        if now >= deadline:
            raise Fault(f"{command.name} telemetry timeout: {detail}")
        sleep(min(.002, deadline - now))


def _write_positions(link, hardware, target, deadline):
    return link.write_commands(positions(target, hardware.axes), deadline - monotonic())


def _pregrasp_timeout(hardware, measured, committed, stable):
    tolerance = hardware.settle_tolerance
    lines = [f"pregrasp did not settle within {hardware.prepare_timeout:g} s "
             f"({stable}/{hardware.settle_frames} stable snapshots, "
             f"tolerance {tolerance:g} rad / {degrees(tolerance):.2f} deg)"]
    if committed != hardware.pregrasp:
        lines.append("  Final pregrasp target has not been sent.")
    outside = []
    for motor, (q, goal) in enumerate(zip(measured, hardware.pregrasp)):
        error = q - goal
        if abs(error) > tolerance:
            outside.append((motor, q, goal, error))
    if outside:
        lines.append("  Joints outside tolerance in the last checked feedback:")
        for motor, q, goal, error in sorted(outside, key=lambda item: abs(item[3]), reverse=True):
            lines.append(f"    motor {motor} ({JOINT_NAMES[motor]}): measured={q:.6f} rad, "
                         f"target={goal:.6f} rad, error={error:+.6f} rad ({degrees(error):+.2f} deg)")
    else:
        lines.append("  All joints were within tolerance in the last checked feedback.")
    return Fault("\n".join(lines))


def run_policy(link, hardware, policy, record, duration=None, *, confirm_prepare,
               begin_policy_confirmation, record_position=None):
    """Run one armed session. Any exception unwinds to the stop path."""
    if duration is None:
        duration = hardware.max_run_seconds
    if not 0 < duration <= hardware.max_run_seconds:
        raise ValueError("duration outside configured runtime limit")
    record(kind="state", phase="DISARMED", at=monotonic())
    record(kind="state", phase="AWAITING_PREPARE_CONFIRMATION", at=monotonic())
    if not confirm_prepare():
        raise Fault("operator declined pregrasp motion")
    try:
        measured = _startup_state(link, hardware, Command.DISABLE)
    except (TransportError, Fault) as exc:
        raise Fault(f"DISARMED startup snapshot: {exc}") from exc
    initial_target = initial_position_target(measured, hardware.axes)
    trajectory = pregrasp_trajectory(
        initial_target, hardware.pregrasp, hardware.axes,
        hardware.prepare_timeout - (hardware.settle_frames - 1) * PERIOD,
    )
    record(kind="state", phase="ARMING", at=monotonic())
    measured = _startup_state(link, hardware, Command.ENABLE, previous=measured)
    deadline = monotonic()
    end_prepare = deadline + hardware.prepare_timeout
    write = _write_positions(link, hardware, initial_target, deadline + PERIOD)
    committed = initial_target
    settled_after = write.sent_at
    deadline += PERIOD
    record(kind="state", phase="PREGRASP", at=monotonic())
    stable = 0
    for target in chain(trajectory, repeat(hardware.pregrasp)):
        if deadline >= end_prepare:
            raise _pregrasp_timeout(hardware, measured, committed, stable)
        deadline = _tick(deadline, hardware)
        replies = _latest_snapshot(link, write)
        measured = measure(replies, hardware, enabled=True, previous=measured, target=committed)
        write = _write_positions(link, hardware, target, min(deadline, end_prepare))
        stamps = [frame.received_at for frame in replies.responses]
        if committed != hardware.pregrasp:
            settled_after = write.sent_at
        elif any(abs(q - goal) > hardware.settle_tolerance for q, goal in zip(measured, hardware.pregrasp)):
            stable = 0
            settled_after = max(stamps)
        elif min(stamps) > settled_after:
            stable += 1
            settled_after = max(stamps)
        committed = target
        if stable >= hardware.settle_frames:
            break

    record(kind="state", phase="AWAITING_POLICY_CONFIRMATION", at=monotonic())
    poll_confirmation = begin_policy_confirmation()
    while True:
        next_deadline = _tick(deadline, hardware)
        replies = _latest_snapshot(link, write)
        measured = measure(replies, hardware, enabled=True, previous=measured, target=committed)
        if any(abs(q - q_goal) > hardware.settle_tolerance for q, q_goal in zip(measured, committed)):
            raise Fault("pregrasp drifted while awaiting policy confirmation")
        approved = poll_confirmation()
        if approved is True:
            break
        if approved is False:
            raise Fault("operator declined policy motion")
        write = _write_positions(link, hardware, committed, next_deadline)
        deadline = next_deadline

    history = History()
    end = deadline + duration
    index = 0
    use_telemetry = hardware.policy_feedback_mode == "telemetry"
    record(kind="state", phase="RUNNING", at=monotonic(), feedback_mode=hardware.policy_feedback_mode)
    while deadline < end:
        deadline = _tick(deadline, hardware)
        if monotonic() >= end:
            break
        if use_telemetry:
            replies = _latest_snapshot(link, write)
        measured = measure(replies, hardware, enabled=True, previous=measured,
                           target=committed, policy_range=True)
        if index == 0:
            history.seed(measured, committed)
        else:
            history.append(measured, committed)
        obs, frames = history.inputs()
        tick_started = monotonic()
        action = policy.predict(obs, frames)
        inference_duration = monotonic() - tick_started
        if monotonic() >= end:
            break
        sim_target = policy_target(action, committed)
        candidate = limit_target(sim_target, committed, hardware.axes)
        feedback = measured
        record(kind="tick", at=tick_started, index=index, measured=measured, committed=committed,
               action=action, sim_target=sim_target, candidate=candidate, feedback_round=replies.number,
               inference_duration_s=inference_duration)
        try:
            if use_telemetry:
                write = _write_positions(link, hardware, candidate, deadline)
                written_at = write.written_at
            else:
                measured, replies = _position_round(link, hardware, candidate, measured, deadline)
                written_at = replies.written_at
        except TransportError as exc:
            raise Fault(f"Stage 2 tick {index}: {exc}") from exc
        committed = candidate
        if record_position is not None:
            record_position(at=written_at, feedback=feedback, command=committed)
        index += 1
    record(kind="state", phase="STOPPING", at=monotonic())
    return index

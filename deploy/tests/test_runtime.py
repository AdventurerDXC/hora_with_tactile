import csv
from dataclasses import replace
import json
from pathlib import Path
import struct
from time import monotonic

import pytest

from hongkong_deploy.commands import initial_position_target, limit_target, policy_target, positions, pregrasp_trajectory
from hongkong_deploy.config import Hardware, hardware_config
from hongkong_deploy.joints import Axis
from hongkong_deploy.observations import History
from hongkong_deploy.protocol import Command, MotorResponse
from hongkong_deploy.recording import PositionRecorder
from hongkong_deploy.runtime import disabled_probe, run_policy
from hongkong_deploy.safety import Fault, check_feedback_angle, measure
from hongkong_deploy.state import Round
from hongkong_deploy.transport import Transport, TransportError
from test_protocol import motor_reply
from test_transport import FakeSerial


def hardware():
    axis = Axis(1., 0., 1., 0., .1, .4, 1., .01, .05)
    return Hardware((axis,) * 17, (.25,) * 17, (20., 28.), (10., 50.),
                    .0001, .02, .04, .1, .12, .05, .02, .004, 2, 1., 1.)


@pytest.fixture
def compact_profile():
    return {
        "urdf_path": "../../assets/HongKong_Hand/urdf/HongKong_Hand.urdf",
        "joint_degrees_verified": True,
        "sequence_echo_verified": True,
        "watchdog_verified": True,
        "broadcast_stop_verified": True,
        "enable_hold_behavior_verified": True,
        "max_tracking_rad": .1,
        "voltage_range_v": [20., 28.],
        "temperature_range_c": [10., 50.],
        "max_reply_lifetime_s": .1,
    }


def test_compact_hardware_uses_urdf_and_common_joint_mapping(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    resolved = hardware_config(compact_profile, profile_path=profile_path)
    assert len(resolved.axes) == 17
    assert (resolved.axes[0].lower, resolved.axes[0].upper) == (.1, 1.5)
    assert (resolved.axes[13].lower, resolved.axes[13].upper) == (-1.2, .5)
    assert all(axis.max_speed == 5.5 and axis.max_tracking == .1 for axis in resolved.axes)
    assert resolved.axes[0].measure(90.) == pytest.approx(1.57079632679)
    assert resolved.axes[0].command(1.57079632679) == pytest.approx(90.)
    assert resolved.startup_feedback_timeout == .30 and resolved.response_timeout == .045


def test_feedback_margin_expands_receive_limits_without_changing_commands(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    compact_profile["feedback_limit_margin_rad"] = .2
    options = hardware_config(compact_profile, profile_path=profile_path)
    axis = options.axes[0]
    assert (axis.lower, axis.upper) == (.1, 1.5)
    assert axis.feedback_limits == pytest.approx((-.1, 1.7))
    for policy_range in (False, True):
        for q in (-.1, 0., 1.7):
            check_feedback_angle(0, axis, q, policy_range=policy_range)
        for q in (-.101, 1.701):
            with pytest.raises(Fault, match="feedback"):
                check_feedback_angle(0, axis, q, policy_range=policy_range)
    with pytest.raises(ValueError, match="position command outside working limits"):
        positions((0., *options.pregrasp[1:]), options.axes)
    assert initial_position_target((0., *options.pregrasp[1:]), options.axes)[0] == .1
    compact_profile["feedback_limit_margin_rad"] = -.2
    with pytest.raises(ValueError, match="nonnegative"):
        hardware_config(compact_profile, profile_path=profile_path)


def test_startup_feedback_timeout_is_independent_of_echo_budget(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    compact_profile["startup_feedback_timeout_s"] = .4
    resolved = hardware_config(compact_profile, profile_path=profile_path)
    assert resolved.startup_feedback_timeout == .4
    assert resolved.response_timeout == .045
    compact_profile["startup_feedback_timeout_s"] = 0.
    with pytest.raises(ValueError, match="startup_feedback_timeout"):
        hardware_config(compact_profile, profile_path=profile_path)


def test_telemetry_mode_can_run_without_sequence_echo(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    compact_profile["sequence_echo_verified"] = False
    with pytest.raises(ValueError, match="sequence_echo_verified"):
        hardware_config(compact_profile, profile_path=profile_path)
    compact_profile["policy_feedback_mode"] = "telemetry"
    assert hardware_config(compact_profile, profile_path=profile_path).policy_feedback_mode == "telemetry"
    compact_profile["policy_feedback_mode"] = "unknown"
    with pytest.raises(ValueError, match="policy_feedback_mode"):
        hardware_config(compact_profile, profile_path=profile_path)


def test_delayed_disabled_reply_needs_larger_query_budget():
    class DelayedReplySerial(FakeSerial):
        def __init__(self):
            super().__init__()
            self.delayed = None

        def write(self, data):
            result = super().write(data)
            if data[1:3] == bytes((2, Command.DISABLE)):
                self.delayed = monotonic() + .055, tuple(self.rx)
                self.rx.clear()
            return result

        @property
        def in_waiting(self):
            if self.delayed and monotonic() >= self.delayed[0]:
                self.rx.extend(self.delayed[1])
                self.delayed = None
            return super().in_waiting

    fake = DelayedReplySerial()
    with Transport(lambda: fake, writable=True, reply_lifetime=.001) as link:
        with pytest.raises(TransportError, match="motor 2 DISABLE query"):
            disabled_probe(link, slot=.0001, timeout=.045)
    assert len(fake.writes) == 3

    fake = DelayedReplySerial()
    with Transport(lambda: fake, writable=True, reply_lifetime=.001) as link:
        snapshot = disabled_probe(link, slot=.0001, timeout=.08)
    assert len(snapshot.responses) == 17 and len(fake.writes) == 17


def test_startup_reaches_pregrasp_on_periodic_telemetry_without_echoes():
    fake = FakeSerial(telemetry_period=.05, echo=False)
    options = replace(hardware(), tx_delay=.003, pregrasp=(.27,) * 17)
    decisions = iter((None, False))
    with pytest.raises(Fault, match="declined policy"):
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            def poll_policy():
                assert all(q == pytest.approx(.27) for q in fake.radians)
                assert [frame.sequence for frame in link.telemetry()[0]] == [0] * 17
                return next(decisions)

            run_policy(link, options, None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=lambda: poll_policy)
    assert [frame[2] for frame in fake.writes[:34]] == [Command.DISABLE] * 17 + [Command.ENABLE] * 17
    assert link.stop_written and not any(fake.enabled)


def test_startup_missing_telemetry_stops_before_enable():
    fake = FakeSerial(drop_id=2, telemetry_period=.05, echo=False)
    with pytest.raises(Fault, match=r"DISARMED startup snapshot: DISABLE telemetry timeout: .*motors \[2\]"):
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, hardware(), None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=None)
    assert fake.writes and all(frame[2] == Command.DISABLE for frame in fake.writes)
    assert link.stop_writes == 3


def test_pregrasp_timeout_lists_joints_outside_tolerance():
    class OffsetSerial(FakeSerial):
        def reply(self, motor, seq):
            if self.enabled[motor] and motor in (2, 14):
                q15 = round(self.radians[motor] * 32768. / 180.)
                return motor_reply(motor, seq, q15 + (4 if motor == 2 else -5))
            return super().reply(motor, seq)

    fake = OffsetSerial()
    options = replace(hardware(), prepare_timeout=.425)
    with pytest.raises(Fault, match="pregrasp did not settle") as error:
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, options, None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=None)
    lines = str(error.value).splitlines()
    assert "0/2 stable snapshots, tolerance 0.004 rad / 0.23 deg" in lines[0]
    assert lines[2].strip() == ("motor 14 (ring_mcp_fe_joint): measured=0.225220 rad, "
                                "target=0.250000 rad, error=-0.024780 rad (-1.42 deg)")
    assert lines[3].strip() == ("motor 2 (thumb_mcp_fe_joint): measured=0.274658 rad, "
                                "target=0.250000 rad, error=+0.024658 rad (+1.41 deg)")
    assert len(lines) == 4 and link.stop_written


def test_pregrasp_timeout_reports_not_enough_stable_snapshots_within_tolerance():
    fake = FakeSerial(telemetry_period=.08, echo=False)
    options = replace(hardware(), prepare_timeout=.475, settle_frames=4)
    with pytest.raises(Fault, match="pregrasp did not settle") as error:
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, options, None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=None)
    message = str(error.value)
    assert "/4 stable snapshots" in message
    assert "All joints were within tolerance in the last checked feedback." in message
    assert "motor " not in message and link.stop_written


def test_compact_hardware_requires_confirmed_angle_mapping(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    compact_profile["joint_degrees_verified"] = False
    with pytest.raises(ValueError, match="joint_degrees_verified"):
        hardware_config(compact_profile, profile_path=profile_path)


def test_compact_hardware_can_tighten_one_axis(compact_profile):
    profile_path = Path(__file__).parents[1] / "configs" / "hardware.yaml"
    compact_profile["axes"] = [{"id": 6, "working_limits_rad": [.1, 1.], "max_speed_rad_s": .5}]
    resolved = hardware_config(compact_profile, profile_path=profile_path)
    assert resolved.axes[6].max_speed == .5
    assert (resolved.axes[6].lower, resolved.axes[6].upper) == (.1, 1.)
    assert resolved.axes[7].max_speed == 5.5
    compact_profile["axes"][0]["max_speed_rad_s"] = 6.
    with pytest.raises(ValueError, match="within URDF limits"):
        hardware_config(compact_profile, profile_path=profile_path)


def test_wrapped_feedback_and_rate_limiting():
    axis = Axis(.01, 0., 100., 0., 0., 4., 1., .01, .05)
    assert axis.measure(-179.9, 1.796) == pytest.approx(1.801)
    candidate = policy_target((4.,) * 17, (.25,) * 17)
    assert limit_target(candidate, (.25,) * 17, hardware().axes) == pytest.approx((.26,) * 17)


def test_pregrasp_is_smooth_and_respects_axis_limits():
    start = (.25,) * 17
    goal = (.31, .22, *start[2:])
    axes = (replace(hardware().axes[0], max_speed=.1), *hardware().axes[1:])
    samples = tuple(pregrasp_trajectory(start, goal, axes, 2.))
    deltas = [b[0] - a[0] for a, b in zip((start, *samples), samples)]
    assert samples[-1] == goal
    assert all(0 < d <= .005 for d in deltas)
    assert deltas[0] == pytest.approx(deltas[-1])
    assert deltas[0] < max(deltas)
    assert all(.22 <= target[1] < .25 for target in samples)
    with pytest.raises(ValueError, match="preparation time"):
        pregrasp_trajectory(start, goal, axes, .2)


def test_snapshot_requires_all_fresh_and_enabled():
    frames = tuple(MotorResponse(i, i, 45, 24., 35., 5, 1.) for i in range(17))
    good = Round(1, .98, .99, frames)
    assert measure(good, hardware(), enabled=True, now=1.01) == pytest.approx((.2471923828125,) * 17)
    for bad, now in ((replace(good, responses=frames[:-1]), 1.01), (good, 1.5),
                     (replace(good, responses=(replace(frames[0], status=4), *frames[1:])), 1.01)):
        with pytest.raises(Fault):
            measure(bad, hardware(), enabled=True, now=now)


@pytest.mark.parametrize("feedback_mode", ("echo", "telemetry"))
def test_history_and_committed_policy_loop(feedback_mode, tmp_path):
    fake = (FakeSerial(telemetry_period=.05, echo=False)
            if feedback_mode == "telemetry" else FakeSerial())
    records = []
    decisions = iter((None, None, True))
    target = (.28,) * 17
    options = replace(hardware(), pregrasp=target, policy_feedback_mode=feedback_mode)
    fake.radians[0] = .05
    options = replace(options, axes=(replace(options.axes[0], lower=0., max_step=.03, max_tracking=.08),
                                      *options.axes[1:]))

    class ProbePolicy:
        def predict(self, obs, history):
            assert len(obs) == 102 and len(history) == 30 and len(history[-1]) == 34
            assert obs[-17:] == history[-1][17:]
            return (.5,) * 17

    def confirm_prepare():
        assert not fake.writes
        return True

    def poll_policy():
        assert all(q == pytest.approx(.28) for q in fake.radians)
        assert not [row for row in records if row["kind"] == "tick"]
        return next(decisions)

    csv_path = tmp_path / "positions.csv"
    with PositionRecorder(csv_path) as positions_log, Transport(
            lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as transport:
        count = run_policy(
            transport, options, ProbePolicy(), lambda **row: records.append(row), .11,
            confirm_prepare=confirm_prepare, begin_policy_confirmation=lambda: poll_policy,
            record_position=positions_log,
        )
    ticks = [row for row in records if row["kind"] == "tick"]
    assert count == len(ticks) == 3
    assert ticks[0]["committed"] == target
    assert ticks[1]["committed"] == ticks[0]["candidate"]
    assert ticks[2]["committed"] == ticks[1]["candidate"]
    assert fake.closed and transport.stop_written and not any(fake.enabled)
    with csv_path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        assert reader.fieldnames == ["time_s", "joint_feedback_rad", "joint_command_rad"]
        rows = list(reader)
    assert len(rows) == count
    times = [float(row["time_s"]) for row in rows]
    assert times[0] == 0. and all(a < b for a, b in zip(times, times[1:]))
    for row, tick in zip(rows, ticks):
        assert json.loads(row["joint_feedback_rad"]) == list(tick["measured"])
        assert json.loads(row["joint_command_rad"]) == list(tick["candidate"])


def test_stage2_stops_on_stale_telemetry(tmp_path):
    fake = FakeSerial(telemetry_period=.025, echo=False)
    options = replace(hardware(), policy_feedback_mode="telemetry", feedback_span=.12)
    ticks = []

    class DropMotorFeedback:
        def predict(self, obs, history):
            fake.drop_id = 2
            return (.1,) * 17

    def record(**event):
        if event["kind"] == "tick":
            ticks.append(event)

    csv_path = tmp_path / "partial_positions.csv"
    with pytest.raises(Fault, match=r"motor 2 feedback age .* exceeds"):
        with PositionRecorder(csv_path) as positions_log, Transport(
                lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, options, DropMotorFeedback(), record, .5,
                       confirm_prepare=lambda: True, begin_policy_confirmation=lambda: lambda: True,
                       record_position=positions_log)
    assert ticks and link.stop_written and not any(fake.enabled)
    with csv_path.open(newline="", encoding="utf-8") as stream:
        assert len(list(csv.DictReader(stream))) == len(ticks)


@pytest.mark.parametrize("start", (.095, 0.))
def test_startup_projects_feedback_to_command_boundary(start):
    fake = FakeSerial()
    fake.radians[0] = start
    options = hardware()
    options = replace(options, axes=(replace(options.axes[0], feedback_margin=.2, max_tracking=.15), *options.axes[1:]),
                      pregrasp=(.12, *options.pregrasp[1:]))

    with pytest.raises(Fault, match="declined policy"):
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, options, None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=lambda: lambda: False)
    position_frames = [frame for frame in fake.writes if frame[1:3] == bytes((0, Command.POSITION))]
    targets = [struct.unpack_from("<f", frame, 4)[0] for frame in position_frames]
    assert targets[0] == pytest.approx(.1)
    assert all(.1 <= value <= .4 for value in targets)


@pytest.mark.parametrize("interrupted", (False, True))
def test_policy_gate_exits_without_predicting_on_decline_or_interrupt(interrupted):
    fake = FakeSerial()

    def poll_policy():
        if interrupted:
            raise KeyboardInterrupt
        return False

    with pytest.raises(KeyboardInterrupt if interrupted else Fault):
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, hardware(), None, lambda **_: None, .1,
                       confirm_prepare=lambda: True, begin_policy_confirmation=lambda: poll_policy)
    assert link.stop_writes == 3 and fake.closed and not any(fake.enabled)


def test_declining_pregrasp_never_sends_enable_or_position():
    fake = FakeSerial()
    with pytest.raises(Fault, match="declined pregrasp"):
        with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
            run_policy(link, hardware(), None, lambda **_: None, .1,
                       confirm_prepare=lambda: False, begin_policy_confirmation=None)
    assert [struct.unpack_from("<BBB", frame) for frame in fake.writes] == [
        (0xA5, 0xFF, Command.DISABLE)
    ] * 3


def test_observation_clips_only_short_input():
    history = History()
    with pytest.raises(RuntimeError):
        history.append((.1,) * 17, (.2,) * 17)
    history.seed((.1,) * 17, (.2,) * 17)
    history.append((.3,) * 17, (6.,) * 17)
    obs, frames = history.inputs()
    assert len(obs) == 102
    assert obs[-17:] == (5.,) * 17
    assert frames[-2][17:] == (.2,) * 17
    assert frames[-1][17:] == (6.,) * 17

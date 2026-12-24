from collections import deque
import struct
import time

import pytest

from hongkong_deploy.protocol import Command, crc16
from hongkong_deploy.transport import Transport, TransportError
from test_protocol import motor_reply


class FakeSerial:
    def __init__(self, *, short=False, drop_id=None, telemetry_period=None, echo=True):
        self.rx = deque()
        self.writes = []
        self.short = short
        self.drop_id = drop_id
        self.telemetry_period = telemetry_period
        self.next_report = time.monotonic()
        self.echo = echo
        self.enabled = [False] * 17
        self.radians = [0.25] * 17
        self.closed = False

    @property
    def in_waiting(self):
        now = time.monotonic()
        if self.telemetry_period is not None and now >= self.next_report:
            self.next_report = now + self.telemetry_period
            for motor in range(17):
                if motor != self.drop_id:
                    self.rx.extend(self.reply(motor, 0))
        return len(self.rx)

    def reply(self, motor, seq):
        q15 = round(self.radians[motor] * 32768. / 180.)
        return motor_reply(motor, seq, q15, 4 | self.enabled[motor])

    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, size):
        if not self.rx:
            time.sleep(.0002)
        return bytes(self.rx.popleft() for _ in range(min(size, len(self.rx))))

    def write(self, data):
        self.writes.append(data)
        for offset in range(0, len(data), 10):
            sof, motor, command, seq, value, checksum = struct.unpack_from("<BBBBfH", data, offset)
            assert sof == 0xA5
            assert crc16(data[offset:offset+8]) == checksum
            if motor == 255:
                self.enabled[:] = [False] * 17
                continue
            if self.short:
                return len(data) - 1
            if command == Command.POSITION:
                self.radians[motor] = value
            if command in (Command.ENABLE, Command.DISABLE):
                self.enabled[motor] = command == Command.ENABLE
            if self.echo and motor != self.drop_id:
                # Invalid sequence and duplicate replies model delayed telemetry.
                self.rx.extend(self.reply(motor, (seq - 1) % 256))
                reply = self.reply(motor, seq)
                self.rx.extend(reply + reply)
        return len(data)

    def close(self):
        self.closed = True


def test_monitor_never_writes():
    fake = FakeSerial()
    with Transport(lambda: fake) as link:
        with pytest.raises(TransportError, match="read-only"):
            link.exchange(((0, Command.DISABLE, 0),), .02)
    assert not fake.writes and fake.closed


def test_echo_and_wrap():
    fake = FakeSerial()
    with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
        link._sequence = 255
        reply = link.exchange(tuple((i, Command.DISABLE, 0.) for i in range(17)), .03)
        assert len(fake.writes[0]) == 170
        assert [f.sequence for f in reply.responses] == [255, *range(1, 17)]
    assert [f[1:4] for f in fake.writes[1:]] == [bytes((255, 7, seq)) for seq in range(17, 20)]
    assert link.stop_written


@pytest.mark.parametrize("short,drop", [(True, None), (False, 2)])
def test_short_or_missing_reply_stops_closed(short, drop):
    fake = FakeSerial(short=short, drop_id=drop)
    with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
        with pytest.raises(TransportError):
            link.exchange(tuple((i, Command.POSITION, 0.) for i in range(17)), .02)
        with pytest.raises(TransportError):
            link.exchange(((0, Command.POSITION, 1.),), .02)
    assert len(fake.writes) == 4
    assert all(frame[1:3] == b"\xff\x07" for frame in fake.writes[1:])


def test_stop_attempts_all_three_broadcasts_after_a_failed_write():
    class FailingStopSerial(FakeSerial):
        def write(self, data):
            if not self.writes:
                self.writes.append(data)
                raise OSError("first broadcast failed")
            return super().write(data)

    fake = FailingStopSerial()
    with Transport(lambda: fake, writable=True, stop_on_close=True, reply_lifetime=.001) as link:
        pass
    assert [frame[1:4] for frame in fake.writes] == [bytes((255, 7, seq)) for seq in range(3)]
    assert fake.closed and link.stop_writes == 2 and not link.stop_written


def test_refuses_sequence_reuse_inside_lifetime():
    fake = FakeSerial()
    with Transport(lambda: fake, writable=True, reply_lifetime=.05) as link:
        link.exchange(((0, Command.DISABLE, 0.),), .02)
        link._sequence = 1
        with pytest.raises(TransportError, match="reused"):
            link.exchange(((0, Command.DISABLE, 0.),), .02)
    assert len(fake.writes) == 1


def test_write_receipt_and_missing_echo_are_distinct():
    fake = FakeSerial(telemetry_period=.003, echo=False)
    with Transport(lambda: fake, writable=True, reply_lifetime=.001) as link:
        batch = ((0, Command.DISABLE, 0.),)
        written = link.write_commands(batch, .02)
        assert written.motor_sent_at[0] <= written.written_at and len(fake.writes) == 1
        with pytest.raises(TransportError, match=r"serial exchange missed its deadline|missing replies"):
            link.exchange(batch, .02)

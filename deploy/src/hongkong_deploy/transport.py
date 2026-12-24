"""One serial owner with one in-flight round and a priority stop path."""

from concurrent.futures import Future, TimeoutError
from dataclasses import dataclass
from queue import Empty, Queue
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4

from .protocol import BROADCAST, Command, MotorResponse, StreamParser, encode_motor_command
from .state import Round, WriteReceipt


STOP_BROADCASTS = 3
SERIAL_READ_TIMEOUT = .002


class TransportError(RuntimeError):
    pass


@dataclass
class Request:
    commands: tuple
    deadline: float
    result: Future
    slot: float
    wait_for_reply: bool


def serial_factory(port, write_timeout):
    def open_port():
        import serial

        return serial.Serial(port, baudrate=460800, bytesize=8, parity="N", stopbits=1,
                             timeout=SERIAL_READ_TIMEOUT, write_timeout=write_timeout, exclusive=True,
                             xonxoff=False, rtscts=False, dsrdtr=False)
    return open_port


class Transport:
    def __init__(self, factory, *, writable=False, stop_on_close=False, reply_lifetime=.1,
                 write_timeout=.2, record=None):
        self.factory = factory
        self.writable = writable
        self.stop_on_close = stop_on_close
        self.reply_lifetime = reply_lifetime
        self._close_timeout = max(1., (STOP_BROADCASTS + 1) * write_timeout + .1)
        self.record = record or (lambda **_: None)
        self.session = uuid4().hex
        self.parser = StreamParser()
        self._requests = Queue(maxsize=1)
        self._stop = Event()
        self._closed = Event()
        self._ready = Future()
        self._thread = Thread(target=self._run_until_closed, daemon=True)
        self._exchange_lock = Lock()
        self._stats_lock = Lock()
        self._motors = {}
        self._tactile = {}
        self._sequence = 0
        self._number = 0
        self._sent_keys = {}
        self.error = None
        self.stop_writes = 0

    @property
    def stop_written(self):
        return self.stop_writes == STOP_BROADCASTS

    def __enter__(self):
        try:
            self._thread.start()
            self._ready.result(timeout=2. + (self.reply_lifetime if self.writable else 0.))
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self._stop.set()
        try:
            closed = self._closed.wait(timeout=self._close_timeout)
        except KeyboardInterrupt:
            self._closed.wait(timeout=self._close_timeout)
            raise
        if not closed:
            raise TransportError("serial worker exceeded its shutdown deadline")

    def telemetry(self):
        with self._stats_lock:
            return tuple(self._motors[i] for i in sorted(self._motors)), dict(self._tactile)

    def exchange(self, commands, timeout):
        """Write a batch and collect its sequence-matched replies."""
        return self._submit(commands, timeout, slot=0., wait_for_reply=True)

    def write_commands(self, commands, timeout, *, slot=0.):
        """Return after writing all bytes. Motor feedback arrives through telemetry()."""
        return self._submit(commands, timeout, slot=slot, wait_for_reply=False)

    def _submit(self, commands, timeout, *, slot, wait_for_reply):
        if not self.writable:
            raise TransportError("serial session is read-only")
        if timeout <= 0:
            raise TransportError("no time remaining for serial exchange")
        commands = tuple(commands)
        if not commands or len({item[0] for item in commands}) != len(commands):
            raise ValueError("an exchange requires distinct motor IDs")
        if any(item[0] == BROADCAST for item in commands):
            raise ValueError("broadcast is reserved for the stop path")
        if slot < 0 or (slot and any(command not in (Command.ENABLE, Command.DISABLE)
                                     for _, command, _ in commands)):
            raise ValueError("paced writes are limited to ENABLE and DISABLE")
        if not self._exchange_lock.acquire(blocking=False):
            raise TransportError("another exchange is already in flight")
        try:
            if self._stop.is_set() or self.error is not None:
                raise TransportError("serial session ended") from self.error
            wait = timeout
            if slot:
                wait += (len(commands) - 1) * (slot + SERIAL_READ_TIMEOUT) + SERIAL_READ_TIMEOUT
            request = Request(commands, monotonic() + wait, Future(), slot, wait_for_reply)
            self._requests.put_nowait(request)
            try:
                return request.result.result(timeout=wait)
            except TimeoutError as exc:
                self._stop.set()
                operation = "exchange" if wait_for_reply else "write"
                raise TransportError(f"serial {operation} missed its deadline") from exc
        finally:
            self._exchange_lock.release()

    def _log(self, **event):
        self.record(session=self.session, **event)

    def _write(self, port, payload, **metadata):
        count = port.write(payload)
        written = monotonic()
        self._log(kind="tx", at=written, data=payload.hex(), bytes_written=count, **metadata)
        if count != len(payload):
            raise TransportError(f"short serial write ({count}/{len(payload)})")
        return written

    def _next_command(self, motor, command, value, sent):
        # The controller also publishes status with sequence 0.
        seq = self._sequence or 1
        if sent - self._sent_keys.get((motor, seq), -float("inf")) <= self.reply_lifetime:
            raise TransportError("sequence would be reused within the verified reply lifetime")
        frame = encode_motor_command(motor, command, seq, value)
        self._sequence = (seq + 1) % 256
        self._sent_keys[motor, seq] = sent
        return seq, frame

    def _check_write_ready(self, request):
        if self._stop.is_set():
            raise TransportError("exchange cancelled before write")
        sent = monotonic()
        if sent >= request.deadline:
            raise TransportError("queued exchange expired before write")
        return sent

    def _send(self, port, request):
        sent = self._check_write_ready(request)
        self._number += 1
        sequences, motor_sent_at, frames = {}, {}, []
        for motor, command, value in request.commands:
            if request.slot and motor_sent_at:
                while not self._stop.is_set() and monotonic() < min(next_slot, request.deadline):
                    self._receive(port)
            stamp = self._check_write_ready(request) if request.slot else sent
            seq, frame = self._next_command(motor, command, value, stamp)
            motor_sent_at[motor] = stamp
            sequences[motor] = seq
            if request.slot:
                written = self._write(port, frame, round=self._number, sequences={motor: seq})
                next_slot = stamp + request.slot
            else:
                frames.append(frame)
        if not request.slot:
            self._check_write_ready(request)
            written = self._write(port, b"".join(frames), round=self._number, sequences=sequences)
        if written > request.deadline:
            raise TransportError("serial write completed after its deadline")
        return WriteReceipt(self._number, sent, written, motor_sent_at), sequences

    def _receive(self, port):
        data = port.read(min(4096, max(1, port.in_waiting)))
        if not data:
            return []
        stamp = monotonic()
        self._log(kind="rx", at=stamp, data=data.hex())
        frames = self.parser.feed(data, stamp)
        with self._stats_lock:
            for frame in frames:
                if isinstance(frame, MotorResponse):
                    self._motors[frame.motor_id] = frame
                else:
                    self._tactile[frame.board_id] = self._tactile.get(frame.board_id, 0) + 1
        return frames

    def _run_until_closed(self):
        try:
            self._run()
        finally:
            self._closed.set()

    def _run(self):
        port = None
        active = None
        try:
            port = self.factory()
            if self.writable:
                # Retire plausible replies from an earlier host session before
                # restarting the wire sequence counter.
                if self._stop.wait(self.reply_lifetime):
                    return
                port.reset_input_buffer()
            self._ready.set_result(None)
            while not self._stop.is_set():
                frames = self._receive(port)
                if active is not None:
                    for frame in frames:
                        if (isinstance(frame, MotorResponse) and sent <= frame.received_at <= active.deadline
                                and expected.get(frame.motor_id) == frame.sequence):
                            replies.setdefault(frame.motor_id, frame)
                    if len(replies) == len(expected):
                        active.result.set_result(Round(self._number, sent, written,
                                                       tuple(replies[i] for i in sorted(replies))))
                        active = None
                    elif monotonic() >= active.deadline:
                        missing = sorted(set(expected) - replies.keys())
                        raise TransportError(f"missing replies in round {self._number}: {missing}")
                if active is None and not self._stop.is_set():
                    try:
                        active = self._requests.get_nowait()
                    except Empty:
                        continue
                    receipt, expected = self._send(port, active)
                    if not active.wait_for_reply:
                        active.result.set_result(receipt)
                        active = None
                        continue
                    sent, written = receipt.sent_at, receipt.written_at
                    replies = {}
        except Exception as exc:
            self.error = exc
            if not self._ready.done():
                self._ready.set_exception(exc)
            self._log(kind="transport_error", at=monotonic(), error=str(exc))
        finally:
            self._stop.set()
            if active is not None and not active.result.done():
                active.result.set_exception(TransportError(str(self.error or "serial session stopped")))
            try:
                pending = self._requests.get_nowait()
            except Empty:
                pass
            else:
                pending.result.set_exception(TransportError("exchange cancelled before write"))
            if port is not None:
                try:
                    if self.stop_on_close:
                        for attempt in range(1, STOP_BROADCASTS + 1):
                            seq = self._sequence
                            self._sequence = (seq + 1) % 256
                            try:
                                stop = encode_motor_command(BROADCAST, Command.DISABLE, seq)
                                self._write(port, stop, broadcast_stop=True, attempt=attempt)
                                self.stop_writes += 1
                            except Exception as exc:
                                self._log(kind="stop_error", at=monotonic(), attempt=attempt, error=str(exc))
                finally:
                    port.close()

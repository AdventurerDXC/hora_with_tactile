"""Bounded asynchronous JSONL and position CSV recording."""

import csv
import json
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread


class Recorder:
    def __init__(self, path=None, capacity=2048):
        self.path = Path(path) if path else None
        self.queue = Queue(maxsize=capacity)
        self.done = Event()
        self.dropped = 0
        self.error = None
        self.thread = None

    def __enter__(self):
        if self.path:
            self.stream = self.path.open("x", encoding="utf-8", newline="")
            self.thread = Thread(target=self._write, daemon=True)
            self.thread.start()
        return self

    def __exit__(self, *_):
        if self.thread:
            self.done.set()
            self.thread.join(timeout=1.)
            if self.thread.is_alive():
                self.error = self.error or RuntimeError("record writer did not finish within one second")

    def __call__(self, **event):
        if self.thread and not self.done.is_set():
            try:
                self.queue.put_nowait(event)
            except Full:
                self.dropped += 1

    def _write(self):
        try:
            with self.stream:
                write = self._event_writer(self.stream)
                while not self.done.is_set() or not self.queue.empty():
                    try:
                        event = self.queue.get(timeout=.05)
                    except Empty:
                        continue
                    write(event)
        except (OSError, ValueError) as exc:
            self.error = exc

    def _event_writer(self, stream):
        def write(event):
            stream.write(json.dumps(event, allow_nan=False, separators=(",", ":")) + "\n")

        return write


class PositionRecorder(Recorder):
    def _event_writer(self, stream):
        writer = csv.writer(stream)
        writer.writerow(("time_s", "joint_feedback_rad", "joint_command_rad"))
        start = None

        def write(event):
            nonlocal start
            if start is None:
                start = event["at"]
            writer.writerow((
                f"{event['at'] - start:.9f}",
                json.dumps(event["feedback"], allow_nan=False, separators=(",", ":")),
                json.dumps(event["command"], allow_nan=False, separators=(",", ":")),
            ))

        return write

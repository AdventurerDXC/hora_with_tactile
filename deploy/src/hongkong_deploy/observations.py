"""Build the same oldest-first observation history as the training task."""

from collections import deque

from .joints import TRAIN_LOWER, TRAIN_UPPER, vector17

HISTORY_LENGTH = 30
PERIOD = .05
ACTION_SCALE = 1 / 24


def frame(measured, committed):
    scaled = tuple((2*q - hi - lo) / (hi - lo)
                   for q, lo, hi in zip(vector17(measured), TRAIN_LOWER, TRAIN_UPPER))
    return scaled + vector17(committed)


class History:
    def __init__(self):
        self.frames = deque(maxlen=HISTORY_LENGTH)

    def reset(self):
        self.frames.clear()

    def seed(self, measured, committed):
        self.reset()
        self.frames.extend([frame(measured, committed)] * HISTORY_LENGTH)

    def append(self, measured, committed):
        if not self.frames:
            raise RuntimeError("seed history from a verified initial state")
        self.frames.append(frame(measured, committed))

    def inputs(self):
        history = tuple(self.frames)
        if len(history) != HISTORY_LENGTH:
            raise RuntimeError("incomplete policy history")
        obs = tuple(min(5., max(-5., value)) for row in history[-3:] for value in row)
        return obs, history

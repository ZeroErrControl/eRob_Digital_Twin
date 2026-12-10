"""Queue model inputs by Isaac timeline time, independent of render/update frequency."""
from collections import deque
import math


FS = 20000
MAX_STEPS = 2000


class ModelClock:
    def __init__(self):
        self.origin = self.previous = None
        self.due = 0
        self.segments = deque()

    def anchor(self, seconds):
        self.origin = self.previous = seconds

    def observe(self, seconds, inputs):
        if not math.isfinite(seconds):
            raise ValueError("Isaac timeline returned an invalid time.")
        if self.origin is None:
            self.anchor(seconds)
        if seconds < self.previous - 1e-8:
            raise ValueError("Timeline moved backwards or looped. Stop and restart the run.")
        self.previous = seconds
        due = math.floor((seconds - self.origin) * FS + 1e-7)
        if due <= self.due:
            return
        self.due = due
        if self.segments and self.segments[-1][1] == inputs:
            self.segments[-1] = (due, inputs)
        else:
            self.segments.append((due, inputs))

    def next(self, completed):
        if not self.segments:
            return None
        end, inputs = self.segments[0]
        steps = min(end - completed, MAX_STEPS)
        if steps <= 0:
            raise ValueError("Inconsistent solver input schedule.")
        if completed + steps == end:
            self.segments.popleft()
        return steps, inputs

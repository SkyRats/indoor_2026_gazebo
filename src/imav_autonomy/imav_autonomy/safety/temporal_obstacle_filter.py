"""Retain nearest recent detection, even after a no-return scan."""
from collections import deque
import math


class TemporalObstacleFilter:
    def __init__(self, persistence):
        if persistence <= 0:
            raise ValueError('persistence must be positive')
        self.persistence = persistence
        self.observations = deque()

    def update(self, distance, now):
        if self.observations and now < self.observations[-1][0]:
            self.observations.clear()
        if math.isfinite(distance) and distance >= 0:
            self.observations.append((now, distance))
        while self.observations and now - self.observations[0][0] > self.persistence:
            self.observations.popleft()
        return min((d for _, d in self.observations), default=math.inf)

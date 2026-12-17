"""Course-over-ground heading observation from a sliding RTK baseline."""

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple


@dataclass
class CogEstimate:
    heading: float
    baseline: float
    local_yaw_change: float


class CourseOverGround:
    def __init__(self, min_baseline: float = 0.30,
                 max_age: float = 2.5, max_yaw_change: float = 0.15):
        self.min_baseline = max(0.01, float(min_baseline))
        self.max_age = max(0.1, float(max_age))
        self.max_yaw_change = max(0.0, float(max_yaw_change))
        self.samples: Deque[Tuple[float, float, float, float]] = deque()

    def reset(self):
        self.samples.clear()

    def add(self, stamp: float, x: float, y: float, local_psi: float):
        self.samples.append((float(stamp), float(x), float(y),
                             float(local_psi)))
        while len(self.samples) > 1 and stamp - self.samples[0][0] > self.max_age:
            self.samples.popleft()

    def estimate(self, now: float) -> Optional[CogEstimate]:
        while len(self.samples) > 1 and now - self.samples[0][0] > self.max_age:
            self.samples.popleft()
        if len(self.samples) < 2:
            return None
        newest = self.samples[-1]
        chosen = None
        for sample in self.samples:
            distance = math.hypot(newest[1] - sample[1],
                                  newest[2] - sample[2])
            if distance >= self.min_baseline:
                chosen = sample
                break
        if chosen is None:
            # A shorter baseline is unusable: the position noise would
            # dominate the heading.
            return None
        dx = newest[1] - chosen[1]
        dy = newest[2] - chosen[2]
        baseline = math.hypot(dx, dy)
        local_change = math.atan2(
            math.sin(newest[3] - chosen[3]),
            math.cos(newest[3] - chosen[3]))
        if abs(local_change) > self.max_yaw_change:
            return None
        return CogEstimate(
            heading=math.atan2(dy, dx),
            baseline=baseline,
            local_yaw_change=local_change)

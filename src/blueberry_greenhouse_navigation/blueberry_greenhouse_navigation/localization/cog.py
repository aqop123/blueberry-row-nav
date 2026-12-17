"""Course-over-ground heading observation from a sliding RTK baseline."""

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

from blueberry_greenhouse_navigation.common.geometry import wrap_to_pi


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
        samples = list(self.samples)
        newest = samples[-1]
        chosen = None
        chosen_index = None
        chosen_baseline = 0.0
        chosen_yaw_change = 0.0
        for index, sample in enumerate(samples[:-1]):
            distance = math.hypot(newest[1] - sample[1],
                                  newest[2] - sample[2])
            if distance < self.min_baseline:
                continue
            local_change = wrap_to_pi(newest[3] - sample[3])
            if abs(local_change) > self.max_yaw_change:
                continue
            # Prefer the longest usable baseline to reduce RTK noise.
            if distance > chosen_baseline:
                chosen = sample
                chosen_index = index
                chosen_baseline = distance
                chosen_yaw_change = local_change
        if chosen is None:
            # A shorter baseline is unusable: the position noise would
            # dominate the heading.
            return None

        points = [
            sample for sample in samples[chosen_index:]
            if abs(wrap_to_pi(newest[3] - sample[3]))
            <= self.max_yaw_change
        ]
        if len(points) >= 2:
            mean_x = sum(sample[1] for sample in points) / len(points)
            mean_y = sum(sample[2] for sample in points) / len(points)
            sxx = sum((sample[1] - mean_x) ** 2 for sample in points)
            syy = sum((sample[2] - mean_y) ** 2 for sample in points)
            sxy = sum((sample[1] - mean_x) * (sample[2] - mean_y)
                      for sample in points)
            heading = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
            dx = newest[1] - chosen[1]
            dy = newest[2] - chosen[2]
            # Principal-axis direction is modulo pi; orient it along travel.
            if math.cos(heading) * dx + math.sin(heading) * dy < 0.0:
                heading += math.pi
        else:
            dx = newest[1] - chosen[1]
            dy = newest[2] - chosen[2]
            heading = math.atan2(dy, dx)
        return CogEstimate(
            heading=wrap_to_pi(heading),
            baseline=chosen_baseline,
            local_yaw_change=chosen_yaw_change)

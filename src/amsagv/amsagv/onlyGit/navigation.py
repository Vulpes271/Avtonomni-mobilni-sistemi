"""Route progress and front-axle path tracking without ROS dependencies."""

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, sin

import numpy as np

from amsagv.graph_gen import tag_map


@dataclass(frozen=True)
class RouteAction:
    name: str
    start: int
    distance: float
    goal: int


class RouteProgress:
    def __init__(self, physical_tags):
        self.physical_tags = set(physical_tags)
        self.actions = []
        self.index = 0
        self.origin = None
        self.last_tag = None
        self.active = False
        self.status = 'waiting'

    @property
    def current(self):
        return self.actions[self.index] if self.actions else None

    @property
    def goal(self):
        return self.actions[-1].goal if self.actions else None

    def cancel(self, status='waiting'):
        self.active = False
        self.status = status

    def load(self, actions, distance=None):
        self.cancel()
        self.actions = []
        self.index = 0
        self.origin = distance
        for name, start, length in actions:
            position = {'left': 0, 'right': 2, 'straight': 4}.get(name)
            links = tag_map.get(start, ())
            if (position is None or position >= len(links) or not links[position]
                    or not isfinite(length) or length <= 0.0):
                self.actions = []
                self.status = 'invalid'
                return False
            goal = links[position]
            if self.actions and self.actions[-1].goal != start:
                self.actions = []
                self.status = 'invalid'
                return False
            self.actions.append(RouteAction(name, start, length, goal))
        if not self.actions:
            return False
        if self.last_tag == self.goal:
            self.cancel('reached')
            return False
        self.active = True
        self.status = 'following'
        if self.last_tag is not None:
            self.observe_tag(self.last_tag, distance)
        return self.active

    def observe_tag(self, tag, distance=None):
        self.last_tag = tag
        if not self.active:
            return
        if tag == self.goal:
            self.cancel('reached')
            return
        for index in range(self.index, len(self.actions)):
            if self.actions[index].start == tag:
                self.index = index
                self.origin = distance
                return

    def complete_virtual_segment(self, distance):
        if not self.active or self.current.goal in self.physical_tags:
            return False
        if self.index + 1 == len(self.actions):
            self.cancel('reached')
        else:
            self.index += 1
            self.origin = distance
        return True

    def advance(self, distance):
        if not self.active or distance is None or not isfinite(distance):
            return
        if self.origin is None:
            self.origin = distance
        if distance < self.origin - 0.05:
            self.cancel('distance_reset')
            return
        while self.active and distance - self.origin >= self.current.distance:
            if self.current.goal in self.physical_tags:
                # Physical RFID is authoritative. Stop if it is missed instead
                # of driving indefinitely beyond the selected destination.
                if distance - self.origin > self.current.distance + 0.15:
                    self.cancel('missed_tag')
                return
            self.origin += self.current.distance
            if self.index + 1 == len(self.actions):
                self.cancel('reached')
                return
            self.index += 1


class FrontPathFollower:
    """Pure pursuit of a polyline by the steered front axle on unmarked gaps."""

    def __init__(self, points, wheelbase=0.1207, speed=0.04, lookahead=0.06, w_max=1.5):
        self.points = np.asarray(points, dtype=float)
        if (self.points.ndim != 2 or self.points.shape[1] != 2 or len(self.points) < 2
                or not np.all(np.isfinite(self.points))):
            raise ValueError('A finite N x 2 polyline is required')
        self.lengths = np.linalg.norm(np.diff(self.points, axis=0), axis=1)
        self.cumulative = np.r_[0.0, np.cumsum(self.lengths)]
        if self.cumulative[-1] <= 0.0:
            raise ValueError('Path must have a positive length')
        self.wheelbase = wheelbase
        self.speed = speed
        self.lookahead = lookahead
        self.w_max = w_max
        self.progress = 0.0
        self.done = False

    def update(self, x, y, yaw, gamma):
        if not all(isfinite(v) for v in (x, y, yaw, gamma)):
            return 0.0, 0.0
        front = np.array([x + self.wheelbase * cos(yaw), y + self.wheelbase * sin(yaw)])
        best = (float('inf'), self.progress)
        for i, length in enumerate(self.lengths):
            if length <= 1e-12 or self.cumulative[i + 1] < self.progress - 0.03:
                continue
            segment = self.points[i + 1] - self.points[i]
            fraction = float(np.clip(np.dot(front - self.points[i], segment) / length ** 2, 0, 1))
            projection = self.points[i] + fraction * segment
            error = float(np.linalg.norm(front - projection))
            if error < best[0]:
                best = (error, self.cumulative[i] + fraction * length)
        self.progress = max(self.progress, best[1])
        self.done = (self.progress >= self.cumulative[-1] - 0.03
                     and np.linalg.norm(front - self.points[-1]) < 0.02)
        if self.done:
            return 0.0, 0.0
        target_s = min(self.cumulative[-1], self.progress + self.lookahead)
        index = min(int(np.searchsorted(self.cumulative, target_s, side='right')) - 1,
                    len(self.lengths) - 1)
        fraction = (target_s - self.cumulative[index]) / max(self.lengths[index], 1e-12)
        target = self.points[index] + fraction * (self.points[index + 1] - self.points[index])
        dx, dy = target - front
        alpha = atan2(sin(atan2(dy, dx) - yaw - gamma),
                      cos(atan2(dy, dx) - yaw - gamma))
        v = self.speed * max(0.0, cos(alpha))
        w = 2.0 * self.speed * sin(alpha) / max(hypot(dx, dy), 0.03)
        return v, max(-self.w_max, min(self.w_max, w))

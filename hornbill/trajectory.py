"""Smooth reference trajectories through waypoints.

Each segment is a minimum-jerk (quintic) polynomial with zero velocity and acceleration
at both ends (Flash and Hogan, J. Neuroscience 5(7), 1985), the standard smooth
point-to-point profile for multirotor waypoints. It gives position, velocity and
acceleration, so the controller can use velocity and acceleration feedforward instead of
chasing step commands.
"""
from dataclasses import dataclass


def min_jerk(p0: float, p1: float, duration: float, t: float) -> tuple:
    """Position, velocity, acceleration at time t of a rest-to-rest move p0 -> p1."""
    if duration <= 0 or t >= duration:
        return p1, 0.0, 0.0
    if t <= 0:
        return p0, 0.0, 0.0
    s = t / duration
    d = p1 - p0
    pos = p0 + d * (10 * s**3 - 15 * s**4 + 6 * s**5)
    vel = d * (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
    acc = d * (60 * s - 180 * s**2 + 120 * s**3) / duration**2
    return pos, vel, acc


@dataclass(frozen=True)
class Waypoint:
    t: float            # time the move to this point starts
    x: float
    y: float
    h: float
    duration: float     # time to get there


class Waypoints:
    """Piecewise minimum-jerk path: each waypoint is reached from the previous one."""

    def __init__(self, start: tuple, points: list):
        self.start = start
        self.points = sorted(points, key=lambda p: p.t)

    def __call__(self, t: float) -> tuple:
        """((x, y, h), (vx, vy, vh), (ax, ay, ah)) at time t."""
        prev = self.start
        for wp in self.points:
            if t < wp.t:
                break
            target = (wp.x, wp.y, wp.h)
            if t < wp.t + wp.duration:
                parts = [min_jerk(a, b, wp.duration, t - wp.t) for a, b in zip(prev, target)]
                return tuple(zip(*parts))
            prev = target
        return tuple(prev), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)

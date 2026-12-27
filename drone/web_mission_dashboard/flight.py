"""Simulation only. ENU metres, unwrapped yaw in degrees, seconds."""
import math
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class Profile:
    distance: float
    speed: float
    ramp: float

    @classmethod
    def build(cls, distance, limit, acceleration=2., jerk=8.):
        # Smoothstep velocity has peak slope 1.5 and peak curvature 6.
        # Two ramps together cover speed * ramp. Reduce peak on short runs.
        speed = min(limit, math.sqrt(distance * acceleration / 1.5),
                    (distance**2 * jerk / 6)**(1/3))
        ramp = max(1.5 * speed / acceleration, math.sqrt(6 * speed / jerk))
        return cls(distance, speed, ramp)

    @property
    def duration(self):
        return self.distance / self.speed + self.ramp if self.speed else 0.

    def sample(self, t):
        if t >= self.duration:
            return self.distance, 0.
        remaining = self.duration - t
        u = min(t, remaining) / self.ramp
        if u >= 1:
            return self.speed * (t - self.ramp / 2), self.speed
        s = self.speed * self.ramp * u**3 * (1 - u / 2)
        return (s if t <= remaining else self.distance - s), self.speed * u**2 * (3 - 2*u)


def turn(start, target):
    return (target - start + 180) % 360 - 180


@dataclass(frozen=True)
class Sample:
    pose: tuple[float, float, float, float]
    rates: tuple[float, float, float, float] = (0., 0., 0., 0.)


class FlightInterface(Protocol):
    def hold(self) -> None: ...
    def advance(self, pose: tuple, target: tuple, speed: float, dt: float) -> Sample: ...


class MockFlight:
    """Follow a straight translation or shortest yaw turn, stopping at each corner."""
    def __init__(self):
        self.hold()

    def hold(self):
        self.command = None

    def advance(self, pose, target, speed, dt):
        if self.command != (target, speed):
            self.command = target, speed
            self.start = pose
            self.elapsed = 0.
            delta = tuple(b-a for a,b in zip(pose[:3], target[:3]))
            angle = turn(pose[3], target[3])
            length = math.hypot(*delta)
            if length and angle:
                raise ValueError("separate rotation and translation")
            self.profile = (Profile.build(length, speed) if length else
                            Profile.build(abs(angle), 90., 180., 720.))
            self.direction = tuple(v/(self.profile.distance or 1.) for v in (*delta,angle))
        self.elapsed += dt
        if self.elapsed >= self.profile.duration:
            self.hold()
            return Sample(target)
        distance, rate = self.profile.sample(self.elapsed)
        return Sample(tuple(a+b*distance for a,b in zip(self.start,self.direction)),
                      tuple(b*rate for b in self.direction))

"""
Trajectories: continuous reference paths parameterized by time.

A trajectory is a curve `t -> p(t)` together with its velocity `v(t) = p'(t)`,
defined for every instant `t >= 0` (seconds since it starts), in the ENU frame
(metres relative to the simulation origin). It fixes *where* the vehicle must be
*and when*: at `t = 12.3 s` there is exactly one reference point and velocity.

The curve itself is continuous; discretization only happens when it is flown.
`FollowTrajectory` (`planner/actions/navigation.py`) samples `p(t)` every
`update_interval` and sends each sample with `v(t)` as a velocity feed-forward,
so the autopilot keeps moving smoothly between samples instead of stopping at
each one. A finer `update_interval` tracks the curve more closely.

Add a new shape by subclassing `Trajectory`: implement `state_at`, `max_speed`
and `to_dict`, and add its `type` to `Trajectory.from_dict` so it can travel in
a plan spec.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, replace
from typing import Literal, Self, TypedDict

from simulator.helpers.coordinates import ENU


class CircularTrajectoryDict(TypedDict):
    """JSON form of `CircularTrajectory`."""

    type: Literal["circular"]
    center: list[float]
    radius: float
    speed: float
    initial_angle_deg: float
    clockwise: bool


class LinearTrajectoryDict(TypedDict):
    """JSON form of `LinearTrajectory`."""

    type: Literal["linear"]
    initial_position: list[float]
    velocity: list[float]


class RunUpTrajectoryDict(TypedDict):
    """JSON form of `RunUpTrajectory`."""

    type: Literal["run_up"]
    end: list[float]
    velocity: list[float]
    duration_s: float


class BackAndForthTrajectoryDict(TypedDict):
    """JSON form of `BackAndForthTrajectory`."""

    type: Literal["back_and_forth"]
    a: list[float]
    b: list[float]
    crossing_s: float


TrajectoryDict = (
    CircularTrajectoryDict
    | LinearTrajectoryDict
    | RunUpTrajectoryDict
    | BackAndForthTrajectoryDict
)


class Trajectory(ABC):
    """A continuous reference path `t -> (p(t), v(t))` in the ENU frame."""

    @abstractmethod
    def state_at(self, t: float) -> tuple[ENU, ENU]:
        """Return reference position and velocity (ENU, m and m/s) at `t` seconds."""

    @property
    @abstractmethod
    def max_speed(self) -> float:
        """Largest reference speed (m/s), for sizing the vehicle's nav speed."""

    @abstractmethod
    def to_dict(self) -> TrajectoryDict:
        """Serialize for the plan spec (JSON)."""

    @abstractmethod
    def scaled(self, factor: float) -> Self:
        """
        Return the same shape scaled by `factor` about the origin, in the same time.

        Positions and speeds are both multiplied by `factor`, so `p'(t) =
        factor * p(t)`: angular rates, phases and the fraction of the path
        covered at any `t` are unchanged.
        """

    @property
    def start(self) -> ENU:
        """Reference position at `t = 0`."""
        return self.state_at(0.0)[0]

    @staticmethod
    def from_dict(d: TrajectoryDict) -> Trajectory:
        """Rebuild a trajectory from `to_dict` output, dispatching on `type`."""
        if d["type"] == "circular":
            return CircularTrajectory(
                center=ENU(*d["center"]),
                radius=d["radius"],
                speed=d["speed"],
                initial_angle_deg=d["initial_angle_deg"],
                clockwise=d["clockwise"],
            )
        if d["type"] == "back_and_forth":
            return BackAndForthTrajectory(
                a=ENU(*d["a"]), b=ENU(*d["b"]), crossing_s=d["crossing_s"]
            )
        if d["type"] == "run_up":
            return RunUpTrajectory(
                end=ENU(*d["end"]),
                velocity=ENU(*d["velocity"]),
                duration_s=d["duration_s"],
            )
        return LinearTrajectory(
            initial_position=ENU(*d["initial_position"]),
            velocity=ENU(*d["velocity"]),
        )


@dataclass(frozen=True)
class CircularTrajectory(Trajectory):
    """
    Horizontal circle at constant altitude `center.z`, at constant speed.

    `initial_angle_deg` is measured counter-clockwise from East; `clockwise`
    reverses the direction of travel.
    """

    center: ENU
    radius: float
    speed: float
    initial_angle_deg: float = 0.0
    clockwise: bool = False

    def __post_init__(self) -> None:
        """Validate the geometry."""
        if self.radius <= 0:
            raise ValueError("radius must be positive")
        if self.speed < 0:
            raise ValueError("speed cannot be negative")

    def state_at(self, t: float) -> tuple[ENU, ENU]:
        """Point on the circle and its tangential velocity at `t`."""
        omega = (-1.0 if self.clockwise else 1.0) * self.speed / self.radius
        theta = math.radians(self.initial_angle_deg) + omega * t
        r = self.radius
        pos = ENU(
            self.center.x + r * math.cos(theta),
            self.center.y + r * math.sin(theta),
            self.center.z,
        )
        vel = ENU(-r * omega * math.sin(theta), r * omega * math.cos(theta), 0.0)
        return pos, vel

    @property
    def max_speed(self) -> float:
        """The constant tangential speed."""
        return self.speed

    def scaled(self, factor: float) -> Self:
        """Return the circle with center, radius and speed scaled by `factor`."""
        return replace(
            self,
            center=self.center.scale(factor),
            radius=self.radius * factor,
            speed=self.speed * factor,
        )

    def to_dict(self) -> CircularTrajectoryDict:
        """Serialize for the plan spec."""
        return {
            "type": "circular",
            "center": list(self.center),
            "radius": self.radius,
            "speed": self.speed,
            "initial_angle_deg": self.initial_angle_deg,
            "clockwise": self.clockwise,
        }


@dataclass(frozen=True)
class LinearTrajectory(Trajectory):
    """Constant-velocity straight line: `p(t) = initial_position + velocity * t`."""

    initial_position: ENU
    velocity: ENU

    def state_at(self, t: float) -> tuple[ENU, ENU]:
        """Point on the line at `t` and the constant velocity."""
        p, v = self.initial_position, self.velocity
        return ENU(p.x + v.x * t, p.y + v.y * t, p.z + v.z * t), v

    @property
    def max_speed(self) -> float:
        """The norm of the constant velocity."""
        return self.velocity.norm()

    def scaled(self, factor: float) -> Self:
        """Return the line with start point and velocity scaled by `factor`."""
        return replace(
            self,
            initial_position=self.initial_position.scale(factor),
            velocity=self.velocity.scale(factor),
        )

    def to_dict(self) -> LinearTrajectoryDict:
        """Serialize for the plan spec."""
        return {
            "type": "linear",
            "initial_position": list(self.initial_position),
            "velocity": list(self.velocity),
        }


@dataclass(frozen=True)
class RunUpTrajectory(Trajectory):
    """
    Speed up from rest, in a straight line, to cross `end` at `velocity`.

    Constant acceleration `velocity / duration_s` from rest: at `t =
    duration_s` the reference is exactly at `end` moving at `velocity`. It
    starts `velocity * duration_s / 2` behind `end` (`start`). After
    `duration_s` it carries on at `velocity`, so a late hand-over still finds
    the vehicle on course.
    """

    end: ENU
    velocity: ENU
    duration_s: float

    def __post_init__(self) -> None:
        """Validate the duration."""
        if self.duration_s <= 0:
            raise ValueError("duration_s must be positive")

    def state_at(self, t: float) -> tuple[ENU, ENU]:
        """Point and velocity at `t`: accelerating, then constant past the end."""
        v, big_t = self.velocity, self.duration_s
        if t >= big_t:
            dt = t - big_t
            return ENU(
                self.end.x + v.x * dt, self.end.y + v.y * dt, self.end.z + v.z * dt
            ), v
        # p(t) = end - v·T/2 + (v/T)·t²/2,  v(t) = (v/T)·t
        k = 0.5 * (t * t / big_t - big_t)
        pos = ENU(self.end.x + v.x * k, self.end.y + v.y * k, self.end.z + v.z * k)
        f = t / big_t
        return pos, ENU(v.x * f, v.y * f, v.z * f)

    @property
    def max_speed(self) -> float:
        """The speed at `end` (and after)."""
        return self.velocity.norm()

    def scaled(self, factor: float) -> Self:
        """Return the run-up with end point and velocity scaled by `factor`."""
        return replace(
            self, end=self.end.scale(factor), velocity=self.velocity.scale(factor)
        )

    def to_dict(self) -> RunUpTrajectoryDict:
        """Serialize for the plan spec."""
        return {
            "type": "run_up",
            "end": list(self.end),
            "velocity": list(self.velocity),
            "duration_s": self.duration_s,
        }


@dataclass(frozen=True)
class BackAndForthTrajectory(Trajectory):
    """
    Shuttle between `a` and `b` forever, one way every `crossing_s` seconds.

    Eased at both ends: `p(t) = a + (b - a) * (1 - cos(pi t / crossing_s)) / 2`,
    so the reference slows to a stop at `a` and `b` and turns around smoothly
    (no instant velocity reversal for the autopilot to overshoot). It starts at
    `a` at rest; the peak speed, mid-way, is `pi |b - a| / (2 crossing_s)`.
    Defined for all `t`, so it suits a plan with no end
    (`TrajectoryPlan(duration_s=math.inf)`).
    """

    a: ENU
    b: ENU
    crossing_s: float

    def __post_init__(self) -> None:
        """Validate the crossing time."""
        if self.crossing_s <= 0:
            raise ValueError("crossing_s must be positive")

    def state_at(self, t: float) -> tuple[ENU, ENU]:
        """Point and velocity at `t` on the eased shuttle."""
        a, b = self.a, self.b
        w = math.pi / self.crossing_s
        f = 0.5 * (1.0 - math.cos(w * t))  # fraction of the way from a to b
        df = 0.5 * w * math.sin(w * t)
        pos = ENU(a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f)
        vel = ENU((b.x - a.x) * df, (b.y - a.y) * df, (b.z - a.z) * df)
        return pos, vel

    @property
    def max_speed(self) -> float:
        """The mid-way peak speed."""
        return math.pi * ENU.distance(self.a, self.b) / (2.0 * self.crossing_s)

    def scaled(self, factor: float) -> Self:
        """Return the shuttle with both ends scaled by `factor` (same timing)."""
        return replace(self, a=self.a.scale(factor), b=self.b.scale(factor))

    def to_dict(self) -> BackAndForthTrajectoryDict:
        """Serialize for the plan spec."""
        return {
            "type": "back_and_forth",
            "a": list(self.a),
            "b": list(self.b),
            "crossing_s": self.crossing_s,
        }

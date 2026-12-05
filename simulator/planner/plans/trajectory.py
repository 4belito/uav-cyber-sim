"""Trajectory plan: a continuous path tied to time."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Self

from simulator.planner.actions import make_follow_trajectory, make_path, make_takeoff
from simulator.planner.plan import Plan, PlanSpec
from simulator.planner.trajectories import Trajectory

if TYPE_CHECKING:
    from simulator.config import Firmware
    from simulator.planner.trajectories import TrajectoryDict


@Plan.register("TrajectoryPlan")
class TrajectoryPlan(Plan):
    """
    A continuous path tied to time.

    - **Path:** a curve `p(t)` with velocity `v(t)` (`trajectory`, e.g.
      `CircularTrajectory`, `LinearTrajectory`), defined for every instant.
    - **Steering:** Logic samples `p(t)` every update interval in GUIDED mode and
      sends each sample with `v(t)` as a velocity feed-forward, so the vehicle
      moves smoothly between samples.
    - **Timing:** set by the curve. The vehicle flies to `p(0)` and hovers there
      until `fly_not_before_s` sim seconds after launch (the FLY action's
      `not_before_s`); `t` seconds later it is at `p(t)`. Vehicles given the
      same `fly_not_before_s` keep their relative positions and timing. Choose it
      late enough for every vehicle to reach its start point (climbing runs at
      ~2.5 m/s). `plan_not_before_s` (before `fly_not_before_s`) keeps it on the
      ground, disarmed, until then (the plan's own `not_before_s`, see `Plan`).
    - **End:** after `duration_s`; the vehicle then hovers at the last sample.

    `navigation_speed` caps the transit to `p(0)` and the tracking; it defaults
    to the curve's top speed + 2 m/s, so the vehicle can catch up after lagging.
    Copter only: a fixed-wing cannot hold `p(0)` while it waits.
    """

    def __init__(
        self,
        name: str,
        trajectory: Trajectory,
        firmware: Firmware,
        fly_not_before_s: float,
        duration_s: float,
        navigation_speed: float | None = None,
        takeoff_alt: float = 5.0,
        plan_not_before_s: float | None = None,
    ) -> None:
        if firmware != "ArduCopter":
            raise ValueError("TrajectoryPlan supports ArduCopter only")
        super().__init__(name=name, not_before_s=plan_not_before_s)
        nav_speed = (
            navigation_speed
            if navigation_speed is not None
            else max(5.0, trajectory.max_speed + 2.0)
        )
        self.extend(Plan.arm(firmware=firmware, navigation_speed=nav_speed))
        self.add(make_takeoff(altitude=takeoff_alt, firmware=firmware))
        self.add(
            make_path(
                wps=[trajectory.start],
                wp_margin=1.0,
                stop_asking_pos=False,
                firmware=firmware,
            )
        )
        self.add(
            make_follow_trajectory(
                trajectory, duration_s, not_before_s=fly_not_before_s
            )
        )

        self._spec = PlanSpec(
            plan_class="TrajectoryPlan",
            kwargs={
                "name": name,
                "trajectory": trajectory.to_dict(),
                "firmware": firmware,
                "fly_not_before_s": fly_not_before_s,
                "duration_s": duration_s,
                "navigation_speed": navigation_speed,
                "takeoff_alt": takeoff_alt,
                "plan_not_before_s": plan_not_before_s,
            },
        )

    @classmethod
    def from_spec(cls, **kwargs: Any) -> Self:
        """Build a TrajectoryPlan from its JSON spec."""
        traj_dict: TrajectoryDict = kwargs["trajectory"]
        return cls(
            name=kwargs["name"],
            trajectory=Trajectory.from_dict(traj_dict),
            firmware=kwargs["firmware"],
            fly_not_before_s=kwargs["fly_not_before_s"],
            duration_s=kwargs["duration_s"],
            navigation_speed=kwargs.get("navigation_speed"),
            takeoff_alt=kwargs.get("takeoff_alt", 5.0),
            plan_not_before_s=kwargs.get("plan_not_before_s"),
        )

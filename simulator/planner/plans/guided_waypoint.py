"""Guided waypoint plan: waypoints sent to the vehicle one at a time."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Self

from simulator.helpers.coordinates import ENU, ENUPose, ENUs
from simulator.helpers.math import enu_bearing
from simulator.planner.actions import (
    make_hold,
    make_land_at,
    make_path,
    make_takeoff,
)
from simulator.planner.plan import Plan, PlanSpec

if TYPE_CHECKING:
    from simulator.config import Firmware


@Plan.register("GuidedWaypointPlan")
class GuidedWaypointPlan(Plan):
    """
    Waypoints sent to the vehicle one at a time.

    - **Path:** an ordered list of waypoints (`wps`), with no times attached.
    - **Steering:** Logic sends one waypoint at a time in GUIDED mode, and the
      next once the vehicle is within `wp_margin` of the current one.
    - **Timing:** set by arrival: each waypoint is reached whenever the vehicle
      gets there, at up to `navigation_speed`. With `fly_not_before_s`, the
      vehicle flies to the first waypoint and hovers there until that many sim
      seconds after launch (the main FLY action's `not_before_s`), so several
      vehicles can set off together. `plan_not_before_s` keeps it on the
      ground, disarmed, until then (the plan's own `not_before_s`, see `Plan`).
    - **Defaults:** `wp_margin`, `navigation_speed` and `takeoff_alt` left as
      None resolve per firmware, the same way as in `AutoPlan` (see
      `simulator.planner.defaults`).
    - **End:** after the last waypoint it lands (`land=True`, the default) or
      holds position.
    """

    def __init__(
        self,
        name: str,
        wps: ENUs,
        firmware: Firmware,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        fly_not_before_s: float | None = None,
        plan_not_before_s: float | None = None,
    ):
        super().__init__(name=name, not_before_s=plan_not_before_s)
        # Skip home (first) and last WP for navigation — matches AutoPlan's
        # save_basic_mission which uses wps[1:-1] for nav waypoints.
        nav_wps = wps[1:-1] if len(wps) > 2 else wps
        # Raw world-bearing; home_heading subtraction deferred to PlaneTakeOff.exec_fn.
        if land_bearing is None and firmware == "ArduPlane" and len(wps) >= 2:
            land_bearing = enu_bearing(wps[-2], wps[-1])
        self.extend(Plan.arm(navigation_speed=navigation_speed, firmware=firmware))
        # Default: the first navigation waypoint's altitude, as in AutoPlan.
        first_wp = wps[1] if len(wps) >= 2 else wps[0]
        self.add(
            make_takeoff(
                altitude=takeoff_alt if takeoff_alt is not None else first_wp.z,
                firmware=firmware,
                land_bearing=land_bearing,
            )
        )
        if fly_not_before_s is not None:
            self.add(
                make_path(
                    wps=[nav_wps[0]],
                    wp_margin=wp_margin,
                    stop_asking_pos=False,
                    firmware=firmware,
                )
            )
            nav_wps = nav_wps[1:]
        self.add(
            make_path(
                wps=nav_wps,
                wp_margin=wp_margin,
                firmware=firmware,
                not_before_s=fly_not_before_s,
            )
        )
        if land:
            self.add(
                make_land_at(
                    wps[-1],
                    firmware=firmware,
                    land_bearing=land_bearing,
                    autoland_alt=autoland_alt,
                    autoland_wp_dist=autoland_wp_dist,
                )
            )
        else:
            self.add(make_hold())

        self._spec = PlanSpec(
            plan_class="GuidedWaypointPlan",
            kwargs={
                "name": name,
                "wps": wps,
                "wp_margin": wp_margin,
                "navigation_speed": navigation_speed,
                "takeoff_alt": takeoff_alt,
                "land_bearing": land_bearing,
                "autoland_alt": autoland_alt,
                "autoland_wp_dist": autoland_wp_dist,
                "land": land,
                "firmware": firmware,
                "fly_not_before_s": fly_not_before_s,
                "plan_not_before_s": plan_not_before_s,
            },
        )

    @classmethod
    def from_spec(cls, **kwargs: Any) -> GuidedWaypointPlan:
        """Create GuidedWaypointPlan from specification dictionary."""
        missing = {"name", "wps", "firmware"} - kwargs.keys()
        if missing:
            raise ValueError(f"Missing spec fields: {sorted(missing)}")

        enu_wps: ENUs = [ENU(*wp) for wp in kwargs["wps"]]

        return cls(
            name=kwargs["name"],
            wps=enu_wps,
            wp_margin=kwargs.get("wp_margin"),
            navigation_speed=kwargs.get("navigation_speed"),
            takeoff_alt=kwargs.get("takeoff_alt"),
            land_bearing=kwargs.get("land_bearing"),
            autoland_alt=kwargs.get("autoland_alt"),
            autoland_wp_dist=kwargs.get("autoland_wp_dist"),
            land=kwargs.get("land", True),
            firmware=kwargs["firmware"],
            fly_not_before_s=kwargs.get("fly_not_before_s"),
            plan_not_before_s=kwargs.get("plan_not_before_s"),
        )

    @classmethod
    def rectangle_traj(
        cls,
        name: str,
        xlen: float,
        ylen: float,
        alt: float,
        enu_origin: ENUPose,
        relative_home: ENUPose,
        firmware: Firmware,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        fly_not_before_s: float | None = None,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """Create a rectangular guided plan."""
        rel_wps = Plan.create_rectangle_path(
            xlen=xlen, ylen=ylen, alt=alt, clockwise=clockwise
        )
        return cls.from_relative_path(
            relative_path=rel_wps,
            firmware=firmware,
            enu_origin=enu_origin,
            relative_home=relative_home,
            name=name,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            takeoff_alt=takeoff_alt,
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
            fly_not_before_s=fly_not_before_s,
            plan_not_before_s=plan_not_before_s,
        )

    @classmethod
    def from_relative_path(
        cls,
        name: str,
        enu_origin: ENUPose,
        relative_home: ENUPose,
        relative_path: ENUs,
        firmware: Firmware,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        fly_not_before_s: float | None = None,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """Create GuidedWaypointPlan from relative path."""
        wps = ENUPose.resolve_path(enu_origin, relative_home, relative_path)
        return cls(
            name=name,
            wps=wps,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            takeoff_alt=takeoff_alt,
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
            firmware=firmware,
            fly_not_before_s=fly_not_before_s,
            plan_not_before_s=plan_not_before_s,
        )

    @classmethod
    def square_traj(
        cls,
        name: str,
        side_len: float,
        alt: float,
        enu_origin: ENUPose,
        relative_home: ENUPose,
        firmware: Firmware,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        fly_not_before_s: float | None = None,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """Create a square guided plan."""
        return cls.rectangle_traj(
            xlen=side_len,
            ylen=side_len,
            alt=alt,
            enu_origin=enu_origin,
            relative_home=relative_home,
            clockwise=clockwise,
            name=name,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            takeoff_alt=takeoff_alt,
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
            firmware=firmware,
            fly_not_before_s=fly_not_before_s,
            plan_not_before_s=plan_not_before_s,
        )

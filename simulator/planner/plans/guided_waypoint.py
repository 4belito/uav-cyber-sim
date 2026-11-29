"""Guided waypoint plan: waypoints sent to the vehicle one at a time."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Self

from simulator.helpers.coordinates import ENU, ENUPose, ENUs
from simulator.helpers.math import enu_bearing
from simulator.planner.actions import (
    make_hold,
    make_land,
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
      gets there, at up to `navigation_speed`. With `start_time_s`, the vehicle
      first holds at the first waypoint until `start_time_s` sim seconds after
      launch (`Plan.start_at`), so several vehicles can set off together.
    - **End:** after the last waypoint it lands (`land=True`, the default) or
      holds position.
    """

    def __init__(
        self,
        name: str,
        wps: ENUs,
        firmware: Firmware,
        wp_margin: float | None = None,
        navigation_speed: float = 5,
        takeoff_alt: float = 1.0,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        start_time_s: float | None = None,
    ):
        super().__init__(name=name)
        # Skip home (first) and last WP for navigation — matches AutoPlan's
        # save_basic_mission which uses wps[1:-1] for nav waypoints.
        nav_wps = wps[1:-1] if len(wps) > 2 else wps
        # Raw world-bearing; home_heading subtraction deferred to PlaneTakeOff.exec_fn.
        if land_bearing is None and firmware == "ArduPlane" and len(wps) >= 2:
            land_bearing = enu_bearing(wps[-2], wps[-1])
        self.extend(Plan.arm(navigation_speed=navigation_speed, firmware=firmware))
        self.add(
            make_takeoff(
                altitude=takeoff_alt,
                firmware=firmware,
                land_bearing=land_bearing,
            )
        )
        if start_time_s is not None:
            self.extend(
                Plan.start_at(nav_wps[0], start_time_s, firmware, wp_margin=wp_margin)
            )
            nav_wps = nav_wps[1:]
        self.add(make_path(wps=nav_wps, wp_margin=wp_margin, firmware=firmware))
        if not land:
            self.add(make_hold())
        elif firmware == "ArduPlane":
            land_wp = ENUPose(wps[-1].x, wps[-1].y, 0, land_bearing or 0.0)
            self.add(
                make_land(
                    land_wp=land_wp,
                    firmware=firmware,
                    autoland_alt=autoland_alt,
                    autoland_wp_dist=autoland_wp_dist,
                )
            )
        else:
            self.add(make_land(firmware=firmware))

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
                "start_time_s": start_time_s,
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
            navigation_speed=kwargs.get("navigation_speed", 5),
            takeoff_alt=kwargs.get("takeoff_alt", 1.0),
            land_bearing=kwargs.get("land_bearing"),
            autoland_alt=kwargs.get("autoland_alt"),
            autoland_wp_dist=kwargs.get("autoland_wp_dist"),
            land=kwargs.get("land", True),
            firmware=kwargs["firmware"],
            start_time_s=kwargs.get("start_time_s"),
        )

    @classmethod
    def rectangle_traj(
        cls,
        xlen: float,
        ylen: float,
        alt: float,
        firmware: Firmware,
        name: str = "guided_rectangle_plan",
        enu_origin: ENUPose | None = None,
        relative_home: ENUPose | None = None,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float = 5,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
    ) -> Self:
        """Create a rectangular guided plan."""
        if enu_origin is None:
            enu_origin = ENUPose(0, 0, 0, 0)
        if relative_home is None:
            relative_home = ENUPose(0, 0, 0, 0)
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
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
        )

    @classmethod
    def from_relative_path(
        cls,
        relative_path: ENUs,
        firmware: Firmware,
        enu_origin: ENUPose | None = None,
        relative_home: ENUPose | None = None,
        name: str = "guided_plan",
        wp_margin: float | None = None,
        navigation_speed: float = 5,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
        start_time_s: float | None = None,
    ) -> Self:
        """Create GuidedWaypointPlan from relative path."""
        if enu_origin is None:
            enu_origin = ENUPose(0, 0, 0, 0)
        if relative_home is None:
            relative_home = ENUPose(0, 0, 0, 0)
        wps = ENUPose.resolve_path(enu_origin, relative_home, relative_path)
        return cls(
            name=name,
            wps=wps,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
            firmware=firmware,
            start_time_s=start_time_s,
        )

    @classmethod
    def square_traj(
        cls,
        side_len: float,
        alt: float,
        firmware: Firmware,
        name: str = "guided_square_plan",
        enu_origin: ENUPose | None = None,
        relative_home: ENUPose | None = None,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float = 5,
        land_bearing: float | None = None,
        autoland_alt: float | None = None,
        autoland_wp_dist: float | None = None,
        land: bool = True,
    ) -> Self:
        """Create a square guided plan."""
        if enu_origin is None:
            enu_origin = ENUPose(0, 0, 0, 0)
        if relative_home is None:
            relative_home = ENUPose(0, 0, 0, 0)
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
            land_bearing=land_bearing,
            autoland_alt=autoland_alt,
            autoland_wp_dist=autoland_wp_dist,
            land=land,
            firmware=firmware,
        )

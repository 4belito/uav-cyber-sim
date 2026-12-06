"""Auto plan: a waypoint mission flown by the autopilot."""

from __future__ import annotations

import hashlib
import os
import tempfile
from pathlib import Path
from typing import TYPE_CHECKING, Any, Self

from pymavlink.dialects.v20.ardupilotmega import MAVLink_mission_item_message as ItemMsg

from simulator.config import MISSIONS_PATH
from simulator.helpers.connections.mavlink.customtypes.mission import MissionLoader
from simulator.helpers.connections.mavlink.enums import CmdNav, Frame
from simulator.helpers.coordinates import ENUPose, ENUs, GRAPose, GRAs
from simulator.planner.actions import (
    make_change_wp_radius,
    make_monitoring,
    make_start_mission,
    make_upload_mission,
)
from simulator.planner.defaults import WP_MARGIN
from simulator.planner.plan import Plan, PlanSpec

if TYPE_CHECKING:
    from simulator.config import Firmware


@Plan.register("AutoPlan")
class AutoPlan(Plan):
    """
    A waypoint mission flown by the autopilot itself.

    - **Path:** an ordered list of waypoints read from a mission file
      (`mission_path`), with no times attached.
    - **Steering:** the whole mission is uploaded once and the autopilot flies it
      on its own in AUTO mode; Logic only monitors progress.
    - **Timing:** set by the autopilot: each waypoint is reached whenever the
      vehicle gets there, at up to `navigation_speed`. `wp_margin` sets the
      autopilot's own acceptance radius (`WP_RADIUS` / `WPNAV_RADIUS`).
    - **Defaults:** `wp_margin`, `navigation_speed` and `takeoff_alt` left as
      None resolve per firmware, the same way as in `GuidedWaypointPlan` (see
      `simulator.planner.defaults`).
    - **End:** when the autopilot reaches the last mission item.

    With `plan_not_before_s`, the vehicle stays on the ground until then (the
    plan's own `not_before_s`, see `Plan`).
    """

    def __init__(
        self,
        name: str,
        mission_path: str,
        firmware: Firmware,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        plan_not_before_s: float | None = None,
    ):
        super().__init__(name=name, not_before_s=plan_not_before_s)
        self.wps: GRAs
        self.mission_path = mission_path
        item_count = MissionLoader().load(mission_path)
        self.add(make_upload_mission(mission_path=self.mission_path))
        radius = wp_margin if wp_margin is not None else WP_MARGIN[firmware]
        self.add(make_change_wp_radius(radius=radius, firmware=firmware))
        self.extend(
            Plan.arm(
                navigation_speed=navigation_speed,
                firmware=firmware,
            )
        )
        self.add(make_start_mission())
        self.add(make_monitoring(item_count - 1, firmware=firmware))

        self._spec = PlanSpec(
            plan_class="AutoPlan",
            kwargs={
                "name": name,
                "mission_path": mission_path,
                "wp_margin": wp_margin,
                "navigation_speed": navigation_speed,
                "firmware": firmware,
                "plan_not_before_s": plan_not_before_s,
            },
        )

    @classmethod
    def from_spec(cls, **kwargs: Any) -> AutoPlan:
        """Create AutoPlan from specification dictionary."""
        missing = {"name", "mission_path"} - kwargs.keys()
        if missing:
            raise ValueError(f"Missing spec fields: {sorted(missing)}")

        return cls(
            name=kwargs["name"],
            mission_path=kwargs["mission_path"],
            firmware=kwargs["firmware"],
            wp_margin=kwargs.get("wp_margin"),
            navigation_speed=kwargs.get("navigation_speed"),
            plan_not_before_s=kwargs.get("plan_not_before_s"),
        )

    @staticmethod
    def _save(mission: MissionLoader, mission_path: str | None) -> str:
        """
        Save `mission` and return the path written.

        Without `mission_path` the file is named after its contents,
        `MISSIONS_PATH/mission_<hash>.waypoints`: different missions never share
        a file, identical ones do (harmless), and the name is the same every run.
        """
        if mission_path is not None:
            mission.save(mission_path)
            return mission_path
        MISSIONS_PATH.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=MISSIONS_PATH, suffix=".tmp")
        os.close(fd)
        mission.save(tmp)
        digest = hashlib.sha256(Path(tmp).read_bytes()).hexdigest()[:12]
        path = MISSIONS_PATH / f"mission_{digest}.waypoints"
        os.replace(tmp, path)
        return str(path)

    @classmethod
    def rectangle_traj(
        cls,
        name: str,
        xlen: float,
        ylen: float,
        alt: float,
        gra_origin: GRAPose,
        relative_home: ENUPose,
        firmware: Firmware,
        mission_path: str | None = None,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land: bool = True,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """Create a rectangular auto plan (see `from_relative_path`)."""
        relative_path = Plan.create_rectangle_path(
            xlen=xlen,
            ylen=ylen,
            alt=alt,
            clockwise=clockwise,
        )
        return cls.from_relative_path(
            relative_path=relative_path,
            firmware=firmware,
            gra_origin=gra_origin,
            relative_home=relative_home,
            name=name,
            mission_path=mission_path,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            takeoff_alt=takeoff_alt,
            land=land,
            plan_not_before_s=plan_not_before_s,
        )

    @classmethod
    def square_traj(
        cls,
        name: str,
        side_len: float,
        alt: float,
        gra_origin: GRAPose,
        relative_home: ENUPose,
        firmware: Firmware,
        mission_path: str | None = None,
        clockwise: bool = True,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land: bool = True,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """Create a square auto plan (see `from_relative_path`)."""
        return cls.rectangle_traj(
            xlen=side_len,
            ylen=side_len,
            alt=alt,
            firmware=firmware,
            gra_origin=gra_origin,
            relative_home=relative_home,
            name=name,
            mission_path=mission_path,
            clockwise=clockwise,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            takeoff_alt=takeoff_alt,
            land=land,
            plan_not_before_s=plan_not_before_s,
        )

    @classmethod
    def from_path(
        cls,
        name: str,
        gra_wps: GRAs,
        firmware: Firmware,
        mission_path: str | None = None,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land: bool = True,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """
        Create an auto plan from absolute waypoints (home first).

        `mission_path` defaults to a file named after the mission (see `_save`).
        """
        mission_path = AutoPlan.save_basic_mission(
            gra_wps,
            mission_path=mission_path,
            land=land,
            takeoff_alt=takeoff_alt,
        )
        return cls(
            name=name,
            mission_path=mission_path,
            firmware=firmware,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            plan_not_before_s=plan_not_before_s,
        )

    @classmethod
    def from_relative_path(
        cls,
        name: str,
        gra_origin: GRAPose,
        relative_home: ENUPose,
        relative_path: ENUs,
        firmware: Firmware,
        mission_path: str | None = None,
        wp_margin: float | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float | None = None,
        land: bool = True,
        plan_not_before_s: float | None = None,
    ) -> Self:
        """
        Create an auto plan from waypoints relative to the vehicle's home.

        `relative_home` places home relative to `gra_origin`. `takeoff_alt` is
        the altitude of the mission's TAKEOFF item (default: the first
        waypoint's). A plane flies straight until it gets there, so a lower one
        lets it turn at the first waypoint instead of overshooting.

        `mission_path` defaults to a file named after the mission (see `_save`),
        so the caller rarely needs to pass it.
        """
        mission_path = AutoPlan.save_basic_mission_from_relative(
            relative_path,
            gra_origin,
            relative_home=relative_home,
            mission_path=mission_path,
            land=land,
            takeoff_alt=takeoff_alt,
        )
        return cls(
            name=name,
            mission_path=mission_path,
            firmware=firmware,
            wp_margin=wp_margin,
            navigation_speed=navigation_speed,
            plan_not_before_s=plan_not_before_s,
        )

    @staticmethod
    def save_basic_mission(
        gra_wps: GRAs,
        mission_path: str | None = None,
        land: bool = True,
        takeoff_alt: float | None = None,
    ) -> str:
        """
        Save HOME, TAKEOFF, waypoints and LAND to a mission file.

        Returns the path written; `mission_path` None names the file after the
        mission (see `_save`).
        """
        wps = gra_wps
        # The file has no target system; the upload uses the vehicle's own.
        target = 1
        mission_loader = MissionLoader(target, target_component=0)
        mission_loader.add_latlonalt(
            lat=wps[0].lat,
            lon=wps[0].lon,
            altitude=0,
            terrain_alt=False,
        )
        # takeoff_alt below cruise lets TECS handle the final climb, avoiding
        # the full-throttle -> cruise jump that causes phugoid oscillation.
        tk_alt = takeoff_alt if takeoff_alt is not None else wps[1].alt
        mission_loader.add(
            ItemMsg(
                target,
                0,
                0,
                Frame.GLOBAL_RELATIVE_ALT,
                CmdNav.TAKEOFF,
                0,
                0,
                0,
                0,
                0,
                0,
                wps[1].lat,
                wps[1].lon,
                tk_alt,
            )
        )
        if len(wps) > 2:
            for wp in wps[1:-1]:
                mission_loader.add_latlonalt(
                    lat=wp.lat,
                    lon=wp.lon,
                    altitude=wp.alt,
                    terrain_alt=False,
                )
        if land:
            mission_loader.add(
                ItemMsg(
                    target,
                    0,
                    0,
                    Frame.GLOBAL_RELATIVE_ALT,
                    CmdNav.LAND,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    wps[-1].lat,
                    wps[-1].lon,
                    0,
                )
            )
        return AutoPlan._save(mission_loader, mission_path)

    @staticmethod
    def save_basic_mission_from_relative(
        relative_path: ENUs,
        gra_origin: GRAPose,
        relative_home: ENUPose,
        mission_path: str | None = None,
        land: bool = True,
        takeoff_alt: float | None = None,
    ) -> str:
        """Convert ENU waypoints to GRAs, save the mission, return its path."""
        gra_wps = GRAPose.resolve_path(gra_origin, relative_home, relative_path)
        return AutoPlan.save_basic_mission(
            gra_wps,
            mission_path=mission_path,
            land=land,
            takeoff_alt=takeoff_alt,
        )

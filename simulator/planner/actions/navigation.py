"""
Defines logic for navigating to local NED waypoints using MAVLink.

Includes:
- GoTo: copter navigation via SET_POSITION_TARGET_GLOBAL_INT.
- PlaneGoTo: plane navigation via DO_REPOSITION in GUIDED mode.
- make_path: factory dispatching by firmware.
- PeriodicTargetStep: base for steps that keep re-sending a moving target
  (pursuit, trajectory following).
- FollowTrajectory / make_follow_trajectory: track a time-parameterized path.
- FollowPlan: track the path a game side keeps re-planning
  (`simulator.localization.game`).
"""

from __future__ import annotations

import logging
import math
from abc import abstractmethod
from typing import TYPE_CHECKING

from simulator.helpers.connections.mavlink.enums import Cmd, Frame, MsgID
from simulator.helpers.connections.mavlink.streams import ask_msg, stop_msg
from simulator.helpers.coordinates import ENU, ENUs
from simulator.planner.action import Action
from simulator.planner.defaults import WP_MARGIN
from simulator.planner.step import Step

if TYPE_CHECKING:
    from simulator.config import Firmware
    from simulator.localization.game.player import PathHolder
    from simulator.planner.trajectories import Trajectory

# A position target, optionally with a velocity feed-forward (ENU, m and m/s).
Target = tuple[ENU, ENU | None]


class GoTo(Step):
    """Step to move the vehicle to a global waypoint."""

    # Arrival radius (m) used when `wp_margin` is None.
    DEFAULT_WP_MARGIN: float = WP_MARGIN["ArduCopter"]

    def __init__(
        self,
        wp: ENU,
        name: str,
        wp_margin: float | None = None,
        msg_pos_interval: int = 100_000,
        stop_asking_pos: bool = True,
    ):
        super().__init__(name)
        self.wp = wp
        self.wp_margin = wp_margin if wp_margin is not None else self.DEFAULT_WP_MARGIN
        self.msg_pos_interval = msg_pos_interval
        self.stop_asking_pos = stop_asking_pos

    def exec_fn(self) -> None:
        """Send the waypoint target, then request the position stream."""
        self._send_target()
        self.mav_manager.send(
            ask_msg(
                self.conn, MsgID.GLOBAL_POSITION_INT, interval=self.msg_pos_interval
            )
        )

    def _send_target(self) -> None:
        """Send SET_POSITION_TARGET_GLOBAL_INT to the target waypoint."""
        self.send_position_target(self.wp)

    def check_fn(self) -> bool:
        """Check if the vehicle has reached the target within wp_margin."""
        pos = self.get_enu_position()
        if pos is not None:
            self.current_pos = pos
            dist = ENU.distance(pos, self.wp)
            logging.info(f"📍 Vehicle {self.sysid}: Distance to target: {dist:.2f}m")
            if dist < self.wp_margin:
                if self.stop_asking_pos:
                    self.mav_manager.send(
                        stop_msg(self.conn, MsgID.GLOBAL_POSITION_INT)
                    )
                return True
        return False


class PlaneGoTo(GoTo):
    """
    GoTo step for ArduPlane using DO_REPOSITION in GUIDED mode.

    SET_POSITION_TARGET_GLOBAL_INT is ignored for lat/lon by ArduPlane; it only
    processes the altitude component. DO_REPOSITION calls set_guided_WP() with
    the full location and is the correct guidance command for fixed-wing GUIDED mode.

    Unlike a copter, a fixed-wing plane cannot stop at a point. When ArduPlane
    receives DO_REPOSITION it flies toward the target and then enters a loiter
    orbit around it at WP_LOITER_RAD (firmware default: 60 m). The plane
    therefore never gets closer than WP_LOITER_RAD to the waypoint center.
    Set WP_LOITER_RAD in your model's parm file to reflect the minimum turn
    radius the airframe can sustain at cruise speed: R_min = v²/(g·tan(bank)).

    wp_margin MUST exceed the model's WP_LOITER_RAD. The default (30 m, see
    `simulator.planner.defaults`) suits the Zephyr's 20 m; a model with a larger
    WP_LOITER_RAD needs a larger wp_margin.
    """

    # Must exceed WP_LOITER_RAD (20 m in gazebo-zephyr.parm).
    DEFAULT_WP_MARGIN: float = WP_MARGIN["ArduPlane"]

    def _send_target(self) -> None:
        """Send DO_REPOSITION to the target lat/lon/alt."""
        gra_wp = self.origin.to_abs(self.wp)
        msg = self.conn.mav.command_int_encode(
            self.conn.target_system,
            self.conn.target_component,
            Frame.GLOBAL_RELATIVE_ALT,
            Cmd.DO_REPOSITION,
            0,
            0,
            -1.0,  # param1: speed (-1 = no change)
            0.0,  # param2: bitmask
            0.0,  # param3: radius (0 = WP_LOITER_RAD)
            float("nan"),  # param4: yaw
            *gra_wp.to_global_int_alt_in_meters(),
        )
        self.mav_manager.send(msg)


def make_path(
    wps: ENUs | None = None,
    wp_margin: float | None = None,
    stop_asking_pos: bool = True,
    firmware: Firmware = "ArduCopter",
    not_before_s: float | None = None,
) -> Action[Step]:
    """
    Create a FLY action with one step per waypoint, dispatched by firmware.

    `not_before_s`: the action begins no earlier (see `Action`).
    """
    name = Action.Names.FLY
    action = Action[Step](name=name, emoji=name.emoji, not_before_s=not_before_s)
    if wps is None:
        return action
    step_cls: type[GoTo] = PlaneGoTo if firmware == "ArduPlane" else GoTo
    for wp in wps:
        action.add(
            step_cls(
                name=f"go to {wp.short()}",
                wp=wp,
                wp_margin=wp_margin,
                stop_asking_pos=stop_asking_pos,
            )
        )
    return action


class PeriodicTargetStep(Step):
    """
    Base for copter steps that keep re-sending a moving position target.

    Every `update_interval` sim seconds (vehicle boot clock, so unaffected by
    `speedup`) it asks `next_target(t)` for a target, with `t` the sim seconds
    since the step started, and sends it via `send_position_target`. A velocity
    in the target is sent as a feed-forward. It also keeps the
    GLOBAL_POSITION_INT stream on, which drives Remote ID.

    Subclasses implement `next_target` (return `None` to skip this update) and
    may override `is_done` (default: never).
    """

    def __init__(
        self,
        name: str,
        update_interval: float,
        pos_interval: int = 100_000,
    ) -> None:
        super().__init__(name)
        self.update_interval = update_interval
        self.pos_interval = pos_interval
        self._t0: float | None = None
        self._last_update: float = -math.inf

    @abstractmethod
    def next_target(self, t: float) -> Target | None:
        """Return the target `t` sim seconds after the step started, or `None`."""

    def is_done(self, t: float) -> bool:
        """Return whether the step is finished at `t`; never, by default."""
        return False

    def exec_fn(self) -> None:
        """Keep the position stream on; the clock starts on the first check."""
        msg = ask_msg(self.conn, MsgID.GLOBAL_POSITION_INT, interval=self.pos_interval)
        self.mav_manager.send(msg)
        self._t0 = None
        self._last_update = -math.inf

    def check_fn(self) -> bool:
        """Send the next target when an update is due; done when `is_done`."""
        now = self.mav_manager.state.sim_time_s()
        if now is None:
            return False
        if self._t0 is None:
            self._t0 = now
        t = now - self._t0
        if self.is_done(t):
            return True
        if now - self._last_update >= self.update_interval:
            target = self.next_target(t)
            if target is not None:
                pos, vel = target
                self.target_pos = pos
                self.send_position_target(pos, velocity=vel)
            self._last_update = now
        return False


class FollowTrajectory(PeriodicTargetStep):
    """
    Track a continuous trajectory for `duration_s` sim seconds.

    Samples `p(t)` every `update_interval` (time since the step started) and
    sends each sample with `v(t)` as a velocity feed-forward, so the copter rides
    along the curve between samples. See `simulator.planner.trajectories`.
    """

    def __init__(
        self,
        trajectory: Trajectory,
        duration_s: float,
        update_interval: float = 0.1,
    ) -> None:
        super().__init__(
            name=f"follow trajectory for {duration_s:g}s",
            update_interval=update_interval,
        )
        self.trajectory = trajectory
        self.duration_s = duration_s

    def next_target(self, t: float) -> Target:
        """Return the reference position and velocity at `t`."""
        if t == 0.0:
            logging.info(f"🛤️ Vehicle {self.sysid}: trajectory started")
        return self.trajectory.state_at(t)

    def is_done(self, t: float) -> bool:
        """Return whether `duration_s` has elapsed."""
        done = t >= self.duration_s
        if done:
            logging.info(f"🛤️ Vehicle {self.sysid}: trajectory finished")
        return done


def make_follow_trajectory(
    trajectory: Trajectory,
    duration_s: float,
    update_interval: float = 0.1,
    not_before_s: float | None = None,
) -> Action[Step]:
    """
    Create a FLY action that tracks `trajectory` for `duration_s` sim seconds.

    `not_before_s`: the action begins no earlier (see `Action`); the trajectory's
    `t = 0` is when it begins.
    """
    name = Action.Names.FLY
    action = Action[Step](name=name, emoji=name.emoji, not_before_s=not_before_s)
    action.add(FollowTrajectory(trajectory, duration_s, update_interval))
    return action


class FollowPlan(PeriodicTargetStep):
    """
    Track the planned path a game side keeps re-planning, for `duration_s`.

    Every `update_interval` it reads the latest `PlannedPath` from `holder`
    (published by a `GamePlayer` thread) and sends its position and velocity at
    the vehicle's current sim time. Until the first plan arrives it sends
    nothing, so the vehicle holds where it is.

    Safety limits, whatever the plan says: no setpoint below `floor_m` (ENU
    metres, i.e. above the ground), and no commanded descent faster than
    `max_descent_mps`, nor any descent at all at the floor (`None`: no limit).
    """

    def __init__(
        self,
        holder: PathHolder,
        duration_s: float,
        update_interval: float = 0.1,
        floor_m: float | None = None,
        max_descent_mps: float | None = None,
    ) -> None:
        super().__init__(
            name=f"follow game plan for {duration_s:g}s",
            update_interval=update_interval,
        )
        self.holder = holder
        self.duration_s = duration_s
        self.floor_m = floor_m
        self.max_descent_mps = max_descent_mps

    def next_target(self, t: float) -> Target | None:
        """Return the latest plan's setpoint at the current sim time, made safe."""
        path = self.holder.get()
        now = self.mav_manager.state.sim_time_s()
        if path is None or now is None:
            return None
        pos, vel = path.at(now)
        return self._safe(pos, vel)

    def _safe(self, pos: ENU, vel: ENU) -> Target:
        """Apply the floor and descent limits to one setpoint."""
        vz = vel.z
        if self.max_descent_mps is not None:
            vz = max(vz, -self.max_descent_mps)
        if self.floor_m is not None and pos.z <= self.floor_m:
            pos = ENU(pos.x, pos.y, self.floor_m)
            vz = max(vz, 0.0)
        return pos, ENU(vel.x, vel.y, vz)

    def is_done(self, t: float) -> bool:
        """Return whether `duration_s` has elapsed."""
        return t >= self.duration_s

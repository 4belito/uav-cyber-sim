"""
Game plan: a vehicle's part in the Doppler localization game.

Both sides climb to their start point and hover until the common game start
(`fly_not_before_s`, the next FLY action's `not_before_s`) — or, with a
`start_velocity`, hover at a run-up point and speed up to cross the start point
at that velocity right at the game start, as in `rid_localization`, where the
game begins with everyone moving. Then:

- **spoofer** — plays its own policy: a `GamePlayer` thread re-plans from its
  true state and the observers' Remote ID beacons (`bind_rid_getter`, the same
  hook `PursuitPlan` uses), and a `FollowPlan` step flies the latest plan.
- **observers** — hold (`make_wait_until`) while the GCS steers them through its
  `ObserverGameController`, which plans from the GCS's UKF estimate.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from typing import TYPE_CHECKING, Any, Self

from simulator.clock import now
from simulator.entities.riddata import RIDData
from simulator.helpers.coordinates import ENU
from simulator.localization.game.model import joint_state
from simulator.localization.game.player import (
    GamePlayer,
    PathHolder,
    Snapshot,
    gpi_state,
)
from simulator.localization.game.policy import Case, GameSettings, Side
from simulator.planner.action import Action
from simulator.planner.actions import (
    make_follow_trajectory,
    make_path,
    make_takeoff,
    make_wait_until,
)
from simulator.planner.actions.navigation import FollowPlan
from simulator.planner.plan import Plan, PlanSpec
from simulator.planner.trajectories import RunUpTrajectory

if TYPE_CHECKING:
    from simulator.config import Firmware
    from simulator.planner.step import Step

RIDGetter = Callable[[int], RIDData | None]


class PlaySpoofer(FollowPlan):
    """
    The spoofer's game: re-plan in the background, fly the latest plan.

    The planner's picture of the world is the spoofer's own: its true state from
    its autopilot, and each observer's position and velocity from that
    observer's latest Remote ID beacon.
    """

    def __init__(
        self,
        case: Case,
        observer_sysids: list[int],
        settings: GameSettings,
        duration_s: float,
    ) -> None:
        super().__init__(
            PathHolder(),
            duration_s,
            floor_m=settings.altitude_floor_m,
            max_descent_mps=settings.max_descent_mps,
        )
        self.observer_sysids = observer_sysids
        self.case = case
        self.settings = settings
        self._get_rid: RIDGetter | None = None
        self._player: GamePlayer | None = None
        self._stepped = False  # seeded run: plan from `check_fn`, no thread

    def set_rid_getter(self, fn: RIDGetter) -> None:
        """
        Set the lookup of other vehicles' latest Remote ID, and warm up.

        Only the vehicle's logic calls this (at startup, long before the game),
        so it is also where the planner's worker process is spawned: then the
        first plan is ready at the start time. (A `GamePlan` is also built in
        the notebook, for its spec; nothing is spawned there.)
        """
        self._get_rid = fn
        self._make_player().warm_up()

    def _make_player(self) -> GamePlayer:
        """Return the planner thread, creating it on first use."""
        if self._player is None:
            self._player = GamePlayer(
                "spoofer",
                self.case,
                len(self.observer_sysids),
                self.settings,
                self._snapshot,
                [self.holder],
            )
        return self._player

    def exec_fn(self) -> None:
        """Start the position stream and the planner thread."""
        super().exec_fn()
        player = self._make_player()
        player.log_plans([self.sysid])
        self._stepped = now.installed() is not None
        if not self._stepped:  # seeded: `check_fn` plans on the clock instead
            player.start()
        logging.info(f"🎲 Vehicle {self.sysid}: game started ({self.case})")

    def check_fn(self) -> bool:
        """Fly the plan; stop the planner thread when done."""
        if self._stepped and self._player is not None:
            self._player.step()
        done = super().check_fn()
        if done and self._player is not None:
            self._player.stop()
            logging.info(f"🎲 Vehicle {self.sysid}: game finished")
        return done

    def _snapshot(self) -> Snapshot | None:
        state = self.mav_manager.state
        msg, clock = state.get("GLOBAL_POSITION_INT"), state.sim_time_s()
        if msg is None or clock is None or self._get_rid is None:
            return None
        own = gpi_state(msg, self.origin)
        observers: list[tuple[ENU, ENU]] = []
        for sysid in self.observer_sysids:
            rid = self._get_rid(sysid)
            if rid is None:
                return None
            observers.append((rid.enu_pos, rid.enu_vel))
        if own is None:
            return None
        return joint_state(observers, own), [clock], None


@Plan.register("GamePlan")
class GamePlan(Plan):
    """
    One vehicle's part in the Doppler localization game.

    - `side` — `"spoofer"` plays its own policy; `"observers"` holds while the
      GCS steers it.
    - `case` — which of the four cases is played (`Case` value).
    - `start` — start point (ENU), reached before `fly_not_before_s` (sim seconds
      after launch, the game start); the game then lasts `duration_s`.
    - `observer_sysids` — the observers, in the order the game state stacks them.
    - `settings` — `GameSettings` (only the spoofer plans; observers ignore it).
    - `navigation_speed` — WPNAV speed; defaults to the game's speed limit + 2 m/s.
    - `start_velocity` — velocity (ENU, m/s) at `start` when the game begins, as
      in `rid_localization`, where every vehicle is already moving. The vehicle
      holds at a run-up point behind `start`, sets off `run_up_s(...)` early and
      speeds up at `run_up_accel_mps2` to cross `start` at `fly_not_before_s` with
      this velocity. `None` (or zero): start from a hover. A hovering start is
      blind for the Doppler UKF (every shift ~0), which can lock it onto a wrong
      position before anyone moves.
    - `plan_not_before_s` — stay on the ground until then (the plan's own
      `not_before_s`, see `Plan`). Leave time to take off and reach the hover
      point before the game start (or the run-up's set-off), or the vehicle
      sets off late (a warning is logged).

    Copter only.
    """

    def __init__(
        self,
        name: str,
        side: Side,
        case: Case,
        start: ENU,
        firmware: Firmware,
        fly_not_before_s: float,
        duration_s: float,
        observer_sysids: list[int],
        settings: GameSettings | None = None,
        navigation_speed: float | None = None,
        takeoff_alt: float = 5.0,
        start_velocity: ENU | None = None,
        run_up_accel_mps2: float = 1.0,
        plan_not_before_s: float | None = None,
    ) -> None:
        if firmware != "ArduCopter":
            raise ValueError("GamePlan supports ArduCopter only")
        run_up = run_up_s(start_velocity, run_up_accel_mps2)
        run_up_traj = (
            RunUpTrajectory(start, start_velocity, run_up)
            if start_velocity is not None and run_up > 0.0
            else None
        )
        # The first FLY after the hover point: the run-up, or the game itself.
        set_off_s = fly_not_before_s - run_up
        super().__init__(name=name, not_before_s=plan_not_before_s)
        settings = settings or GameSettings()
        p = settings.params
        speed_max = max(p.observer_speed_max, p.spoofer_speed_max) * settings.scale
        nav_speed = navigation_speed or max(5.0, speed_max + 2.0)
        self.extend(Plan.arm(firmware=firmware, navigation_speed=nav_speed))
        self.add(make_takeoff(altitude=takeoff_alt, firmware=firmware))
        hover_point = start if run_up_traj is None else run_up_traj.start
        self.add(
            make_path(
                wps=[hover_point],
                wp_margin=1.0,
                stop_asking_pos=False,
                firmware=firmware,
            )
        )
        if run_up_traj is not None:
            self.add(
                make_follow_trajectory(run_up_traj, run_up, not_before_s=set_off_s)
            )
        self._play: PlaySpoofer | None = None
        if side == "spoofer":
            self._play = PlaySpoofer(case, observer_sysids, settings, duration_s)
            fly: Action[Step] = Action(
                name=Action.Names.FLY,
                emoji=Action.Names.FLY.emoji,
                # Without a run-up the game itself leaves the hover point.
                not_before_s=None if run_up_traj is not None else fly_not_before_s,
            )
            fly.add(self._play)
            self.add(fly)
        else:
            # Hover (at the start point, or after the run-up) until the game
            # ends; the GCS steers the observers meanwhile.
            self.add(make_wait_until(fly_not_before_s + duration_s))

        self._spec = PlanSpec(
            plan_class="GamePlan",
            kwargs={
                "name": name,
                "side": side,
                "case": case.value,
                "start": list(start),
                "firmware": firmware,
                "fly_not_before_s": fly_not_before_s,
                "duration_s": duration_s,
                "observer_sysids": observer_sysids,
                "settings": settings.to_dict(),
                "navigation_speed": navigation_speed,
                "takeoff_alt": takeoff_alt,
                "start_velocity": (
                    list(start_velocity) if start_velocity is not None else None
                ),
                "run_up_accel_mps2": run_up_accel_mps2,
                "plan_not_before_s": plan_not_before_s,
            },
        )

    def bind_rid_getter(self, fn: RIDGetter) -> None:
        """Give the spoofer's planner the observers' Remote ID (Logic calls this)."""
        if self._play is not None:
            self._play.set_rid_getter(fn)

    @classmethod
    def from_spec(cls, **kwargs: Any) -> Self:
        """Build a GamePlan from its JSON spec."""
        return cls(
            name=kwargs["name"],
            side=kwargs["side"],
            case=Case(kwargs["case"]),
            start=ENU(*kwargs["start"]),
            firmware=kwargs["firmware"],
            fly_not_before_s=kwargs["fly_not_before_s"],
            duration_s=kwargs["duration_s"],
            observer_sysids=list(kwargs["observer_sysids"]),
            settings=GameSettings.from_dict(kwargs["settings"]),
            navigation_speed=kwargs.get("navigation_speed"),
            takeoff_alt=kwargs.get("takeoff_alt", 5.0),
            start_velocity=(
                ENU(*kwargs["start_velocity"])
                if kwargs.get("start_velocity") is not None
                else None
            ),
            run_up_accel_mps2=kwargs.get("run_up_accel_mps2", 1.0),
            plan_not_before_s=kwargs.get("plan_not_before_s"),
        )


def run_up_s(start_velocity: ENU | None, accel_mps2: float = 1.0) -> float:
    """
    Seconds a `GamePlan` run-up takes to reach `start_velocity` from rest.

    The vehicle sets off this long before the game's start time (and must reach
    its run-up point by then: allow for it when choosing `fly_not_before_s`).
    """
    if start_velocity is None:
        return 0.0
    return start_velocity.norm() / accel_mps2

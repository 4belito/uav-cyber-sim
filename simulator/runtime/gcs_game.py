"""
GCS-side observer control for the Doppler localization game.

A GCS with an `ObserverGame` controller (after its `DopplerLocalization`) steers
its observers itself: they fly `GamePlan(side="observers")`, which just holds after
the start, while an
`ObserverGameController` (the `InterventionRunner` pattern) commands them over
their owner command links:

- one `MAVLinkManager` per observer on its `cmd_conn`, fed with that observer's
  telemetry (`feed`), and a `FollowPlan` step bound to it (run by `tick`);
- a `GamePlayer` thread that re-plans all observers jointly from their telemetry
  and the GCS's Doppler UKF estimate of the spoofer.
"""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING

from simulator.control.base import Controller
from simulator.control.commander import VehicleCommander
from simulator.localization.game.model import joint_state
from simulator.localization.game.player import (
    GamePlayer,
    PathHolder,
    Snapshot,
    gpi_state,
)
from simulator.planner.action import State
from simulator.planner.actions.navigation import FollowPlan

if TYPE_CHECKING:
    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.helpers.connections import MAVConnection
    from simulator.helpers.coordinates import ENU, GRA
    from simulator.localization.doppler import DopplerUKF
    from simulator.localization.game.observer import ObserverGame


class ObserverGameController(Controller):
    """Plan and command a GCS's observers (see the module docstring)."""

    def __init__(
        self,
        game: ObserverGame,
        cmd_conns: dict[int, MAVConnection],
        gra_origin: GRA,
        ukf: DopplerUKF,
        stepped: bool = False,
    ) -> None:
        self.game = game
        # Seeded run: plan from `tick` on the clock, not on the player's thread.
        self._stepped = stepped
        self.gra_origin = gra_origin
        self.ukf = ukf
        self._cmds: dict[int, VehicleCommander] = {}
        self._steps: dict[int, FollowPlan] = {}
        holders: list[PathHolder] = []
        for sysid in game.observer_sysids:
            cmd = VehicleCommander(sysid, cmd_conns[sysid], gra_origin)
            holder = PathHolder()
            step = FollowPlan(
                holder,
                game.duration_s,
                floor_m=game.settings.altitude_floor_m,
                max_descent_mps=game.settings.max_descent_mps,
            )
            cmd.bind(step)
            self._cmds[sysid], self._steps[sysid] = cmd, step
            holders.append(holder)
        self._watches = frozenset(game.observer_sysids)
        self._player = GamePlayer(
            "observers",
            game.case,
            len(game.observer_sysids),
            game.settings,
            self._snapshot,
            holders,
        )
        self._player.log_plans(game.observer_sysids)
        self._player.warm_up()  # the planner is ready when the game starts
        self._started = False

    @property
    def watches(self) -> frozenset[int]:
        """Return the observers this controller steers."""
        return self._watches

    @property
    def tick_interval_s(self) -> float:
        """Return the cadence the observers' `FollowPlan` steps need."""
        return min(step.update_interval for step in self._steps.values())

    def feed(self, sysid: int, msg: mavlink.MAVLink_message) -> None:
        """Cache one of an observer's telemetry messages."""
        self._cmds[sysid].feed(msg)

    def tick(self, sysid: int) -> None:
        """Advance this observer's control: start at `fly_not_before_s`, then follow."""
        elapsed = self._cmds[sysid].state.sim_elapsed_s()
        if elapsed is None or elapsed < self.game.fly_not_before_s:
            return
        if not self._started:
            self._started = True
            # Track from the game start, as rid_localization does (also resets a
            # UKF that ran before the game).
            self.ukf.start()
            if not self._stepped:
                self._player.start()
            logging.info(f"🎲 GCS: observer game started ({self.game.case})")
        if self._stepped:
            self._player.step()
        step = self._steps[sysid]
        if step.state not in (State.DONE, State.FAILED):
            step.act()

    def stop(self) -> None:
        """Stop re-planning."""
        self._player.stop()

    def _snapshot(self) -> Snapshot | None:
        observers: list[tuple[ENU, ENU]] = []
        clocks: list[float] = []
        for sysid in self.game.observer_sysids:
            state = self._cmds[sysid].state
            msg, clock = state.get("GLOBAL_POSITION_INT"), state.sim_time_s()
            own = gpi_state(msg, self.gra_origin) if msg is not None else None
            if own is None or clock is None:
                return None
            observers.append(own)
            clocks.append(clock)
        spoofer = self.ukf.latest(self.game.spoofer_sysid)
        cov = self.ukf.latest_covariance(self.game.spoofer_sysid)
        if spoofer is None:
            return None
        return joint_state(observers, spoofer), clocks, cov

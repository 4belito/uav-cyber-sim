"""
Running a game side live: background re-planning and its path slots.

Planning takes ~1 s of CPU (iLQ). Done on a thread it would hold the GIL ~60% of
the time and starve the host process (Logic's loop and RID broadcasts, the GCS's
telemetry receivers), so it runs in a **worker process**: a `GamePlayer` thread
takes a snapshot of the joint state every `replan_s` of sim time, sends it to the
worker, waits (without the GIL) for the plan, and publishes each own vehicle's
path to a `PathHolder`. `FollowPlan` steps (`planner/actions/navigation.py`) read
the holders and send the setpoints at their own rate.

In a seeded run there is no thread: the host's clocked loop calls
`GamePlayer.step` every clock step, which plans in place when one is due, so
each plan takes effect at the same sim time in every run.

Each vehicle runs its own sim clock (headless SITLs boot seconds apart), so a
snapshot carries one clock reading per own vehicle and each path is stamped with
its vehicle's clock.
"""

from __future__ import annotations

import contextlib
import dataclasses
import logging
import multiprocessing as mp
import threading
import time
from typing import TYPE_CHECKING

from simulator.config import DATA_PATH
from simulator.helpers.coordinates import ENU, GRA
from simulator.helpers.logging.data_logger import DataLogger
from simulator.localization.game.policy import (
    Case,
    GameSettings,
    PlannedPath,
    Planner,
    Side,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence
    from multiprocessing.connection import Connection

    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.localization.game.model import FloatArray

# A snapshot: the joint state, each own vehicle's sim clock at that moment, and
# the planning side's covariance of the spoofer's `[p, v]` (`None`: not known).
Snapshot = tuple["FloatArray", list[float], "FloatArray | None"]
# A worker's reply: the paths and the solver's convergence (`None`: no solver),
# or the error message.
Reply = tuple[list[PlannedPath], bool | None, str] | str

_POLL_S = 0.02


class PathHolder:
    """Thread-safe slot holding a vehicle's latest planned path."""

    def __init__(self) -> None:
        self._path: PlannedPath | None = None
        self._lock = threading.Lock()

    def set(self, path: PlannedPath) -> None:
        """Publish a new path."""
        with self._lock:
            self._path = path

    def get(self) -> PlannedPath | None:
        """Return the latest path, if any."""
        with self._lock:
            return self._path


def _plan_worker(
    conn: Connection, side: Side, case: Case, n_observers: int, settings: GameSettings
) -> None:
    """Worker process: keep a `Planner` (warm start, RNG) and answer plan requests."""
    planner = Planner(side, case, n_observers, settings)
    try:
        while (request := conn.recv()) is not None:
            try:
                paths = planner.plan(*request)
                sol = planner.last_solution if planner.policy == "optimal" else None
                reply: Reply = (
                    paths,
                    None if sol is None else sol.converged,
                    ""
                    if sol is None
                    else f"{sol.iterations} it, J={sol.objective:.3f}",
                )
            except Exception as e:  # report it; the host keeps flying the last plan
                reply = f"{type(e).__name__}: {e}"
            conn.send(reply)
    except (EOFError, OSError):
        pass  # the host is gone (finished or killed): just exit


class GamePlayer(threading.Thread):
    """
    Re-plan one side every `settings.replan_s` of sim time, in a worker process.

    `snapshot()` returns the joint state and own vehicles' clocks, or `None` when
    something is not known yet (then it simply tries again shortly).
    """

    def __init__(
        self,
        side: Side,
        case: Case,
        n_observers: int,
        settings: GameSettings,
        snapshot: Callable[[], Snapshot | None],
        holders: Sequence[PathHolder],
    ) -> None:
        super().__init__(daemon=True, name=f"game-{side}")
        self.side = side
        self.replan_s = settings.replan_s
        self.snapshot = snapshot
        self.holders = list(holders)
        self._stop_event = threading.Event()
        self._warned_unconverged = False
        self._next_plan: float | None = None  # first own clock of the next plan
        self._plan_logs: list[DataLogger] = []
        # "spawn": the host has threads, which `fork` would copy in a broken state.
        ctx = mp.get_context("spawn")
        self._conn, child = ctx.Pipe()
        self._worker = ctx.Process(
            target=_plan_worker,
            args=(child, side, case, n_observers, settings),
            daemon=True,
            name=f"game-planner-{side}",
        )

    def warm_up(self) -> None:
        """
        Start the worker process now, ahead of the game.

        Spawning it (a fresh interpreter importing numpy and the planner) takes
        ~1.5-2.5 s; done at the game start, that delays the first plan, so the
        vehicles set off late. Call this when the game is set up. Idempotent;
        `run` starts the worker itself if nobody did.
        """
        if self._worker.pid is None:
            self._worker.start()

    def log_plans(self, sysids: Sequence[int]) -> None:
        """
        Log every plan to `data/game_plans/veh_<sysid>.jsonl`, one file per own vehicle.

        `sysids` are the own vehicles, in the order of `holders`. Each record is
        the snapshot (`x0`, joint state in world units, and the vehicle's
        `clock`) and that vehicle's planned path (`t0`, `dt`, `positions`,
        `velocities`), for comparing planned and flown paths after a run.
        """
        self._plan_logs = [
            DataLogger(path=DATA_PATH / "game_plans", sysid=s) for s in sysids
        ]

    def run(self) -> None:
        """Plan whenever a re-plan is due, until stopped."""
        self.warm_up()
        try:
            while not self._stop_event.is_set():
                self._poll()
                time.sleep(_POLL_S)
            self._conn.send(None)
        except (EOFError, OSError):
            return  # the host is shutting down and its worker is already gone
        self._worker.join(timeout=2.0)
        if self._worker.is_alive():
            self._worker.terminate()

    def step(self) -> None:
        """
        Re-plan now if one is due, in the caller's thread (seeded runs).

        A seeded run calls this from its clocked loop at every step instead of
        `start`ing the thread: the snapshot is taken at a fixed clock step and
        the clock waits for the plan, so the plan reaches the vehicles at the
        same sim time in every run. (The thread's plans land whenever the
        worker answers in wall time.) `stop` still shuts the worker down.
        """
        if self._stop_event.is_set():
            return
        self.warm_up()
        try:
            self._poll()
        except (EOFError, OSError):
            self._stop_event.set()  # the host is shutting down

    def _poll(self) -> None:
        """Plan once if a re-plan is due (`replan_s` after the last one)."""
        snap = self.snapshot()
        if snap is None:
            return
        x0, clocks, prior_cov = snap
        if self._next_plan is None or clocks[0] >= self._next_plan:
            self._next_plan = clocks[0] + self.replan_s
            self._plan(x0, clocks, prior_cov)

    def _plan(
        self, x0: FloatArray, clocks: Sequence[float], prior_cov: FloatArray | None
    ) -> None:
        self._conn.send((x0, clocks[0], prior_cov))
        reply: Reply = self._conn.recv()  # waits without the GIL
        if isinstance(reply, str):  # keep flying the previous plan
            logging.error(f"🎲 Game planner ({self.side}) failed: {reply}")
            return
        paths, converged, stats = reply
        if converged is False and not self._warned_unconverged:
            self._warned_unconverged = True  # once: it may recur every re-plan
            logging.warning(
                f"🎲 Game planner ({self.side}) hit max_iterations without "
                f"converging ({stats}); flying its best plan so far"
            )
        elif converged is not None:
            logging.debug(f"🎲 Game planner ({self.side}): {stats}")
        for holder, path, clock in zip(self.holders, paths, clocks, strict=True):
            holder.set(dataclasses.replace(path, t0=clock))
        for log, path, clock in zip(self._plan_logs, paths, clocks, strict=False):
            log.write(
                {
                    "type": "game_plan",
                    "side": self.side,
                    "clock": clock,
                    "x0": x0.tolist(),
                    "t0": clock,
                    "dt": path.dt,
                    "positions": path.positions.tolist(),
                    "velocities": path.velocities.tolist(),
                    "converged": converged,
                }
            )

    def stop(self) -> None:
        """Stop re-planning (the worker process exits too)."""
        self._stop_event.set()
        if not self.is_alive() and self._worker.is_alive():
            # Warmed up but never started (the game did not begin): `run` will
            # not shut the worker down, so do it here.
            with contextlib.suppress(EOFError, OSError):
                self._conn.send(None)
            self._worker.join(timeout=2.0)
            if self._worker.is_alive():
                self._worker.terminate()


def gpi_state(
    msg: mavlink.MAVLink_global_position_int_message, origin: GRA
) -> tuple[ENU, ENU] | None:
    """Return (position, velocity) in ENU from a fix; `None` before the EKF has one."""
    if msg.lat == 0 and msg.lon == 0:
        return None
    pos = origin.to_rel(GRA.from_global_int(msg.lat, msg.lon, msg.alt))
    return pos, ENU.from_ned(msg.vx / 100, msg.vy / 100, msg.vz / 100)

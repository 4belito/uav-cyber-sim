"""Module defining a Wait step for plans."""

from __future__ import annotations

from simulator.helpers.connections.mavlink.enums import MsgID
from simulator.helpers.connections.mavlink.streams import ask_msg
from simulator.planner.action import Action
from simulator.planner.step import Step


class Wait(Step):
    """
    Step that waits `t` **sim** seconds (vehicle boot clock), so the wait is
    unaffected by `speedup` or host load.
    """

    def __init__(self, name: str, t: float) -> None:
        super().__init__(name)
        self.t = t
        self._deadline: float | None = None

    def exec_fn(self) -> None:
        """Ensure a timestamped stream is flowing; the deadline is set on first tick."""
        msg = ask_msg(self.conn, MsgID.GLOBAL_POSITION_INT, interval=100_000)
        self.mav_manager.send(msg)
        self._deadline = None

    def check_fn(self) -> bool:
        """Return True once `t` sim seconds have elapsed."""
        now = self.mav_manager.state.sim_time_s()
        if now is None:
            return False
        if self._deadline is None:
            self._deadline = now + self.t
        return now >= self._deadline


class WaitUntil(Step):
    """
    Step that holds until `t_s` sim seconds after the vehicle was first heard.

    The time is `VehicleState.sim_elapsed_s`, which starts near 0 at launch for
    every vehicle whatever drives the sim clock (headless SITL or Gazebo). So
    the same `t_s` gives several vehicles a common start after each has finished
    its own variable-length setup (arming, climbing). They are launched together,
    so their clocks start within a few seconds of each other. Also keeps the
    GLOBAL_POSITION_INT stream (and so Remote ID) flowing while it waits.
    """

    def __init__(self, t_s: float, pos_interval: int = 100_000) -> None:
        super().__init__(name=f"wait until t={t_s:g}s")
        self.t_s = t_s
        self.pos_interval = pos_interval

    def exec_fn(self) -> None:
        """Ensure a timestamped stream is flowing."""
        msg = ask_msg(self.conn, MsgID.GLOBAL_POSITION_INT, interval=self.pos_interval)
        self.mav_manager.send(msg)

    def check_fn(self) -> bool:
        """Return True once `t_s` sim seconds have passed since launch."""
        elapsed = self.mav_manager.state.sim_elapsed_s()
        return elapsed is not None and elapsed >= self.t_s


class HoldStep(Step):
    """
    Restarts the GLOBAL_POSITION_INT stream (which the preceding GoTo stops)
    and then holds forever so the plan never completes and RID keeps broadcasting.
    """

    def __init__(self, pos_interval: int = 100_000) -> None:
        super().__init__(name="hold position")
        self.pos_interval = pos_interval

    def exec_fn(self) -> None:
        """Re-request position messages that GoTo stopped on arrival."""
        msg = ask_msg(self.conn, MsgID.GLOBAL_POSITION_INT, interval=self.pos_interval)
        self.mav_manager.send(msg)

    def check_fn(self) -> bool:
        """Never completes — keeps the plan alive so RID keeps broadcasting."""
        return False


def make_hold() -> Action[Step]:
    """Create a WAIT action that restarts position messages and holds indefinitely."""
    name = Action.Names.WAIT
    hold_action: Action[Step] = Action(name=name, emoji=name.emoji)
    hold_action.add(HoldStep())
    return hold_action


def make_wait_until(t_s: float) -> Action[Step]:
    """Create a WAIT action that holds until `t_s` sim seconds after launch."""
    name = Action.Names.WAIT
    action: Action[Step] = Action(name=name, emoji=name.emoji)
    action.add(WaitUntil(t_s))
    return action

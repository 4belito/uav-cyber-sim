"""Pursuit plan: chase another vehicle's broadcast position."""

from __future__ import annotations

import logging
from collections.abc import Callable
from typing import TYPE_CHECKING, Any, Self

from simulator.entities.riddata import RIDData
from simulator.planner.action import Action
from simulator.planner.actions import make_takeoff
from simulator.planner.actions.navigation import PeriodicTargetStep
from simulator.planner.plan import Plan, PlanSpec
from simulator.planner.step import Step

if TYPE_CHECKING:
    from simulator.config import Firmware
    from simulator.planner.actions.navigation import Target

RIDGetter = Callable[[int], RIDData | None]


class PursueStep(PeriodicTargetStep):
    """
    Looping step that continuously commands the vehicle toward a target's
    last known Remote ID position. Never completes — the pursuer keeps
    flying until the simulation is stopped.
    """

    def __init__(
        self,
        name: str,
        target_sysid: int,
        update_interval: float = 1.0,
    ) -> None:
        super().__init__(name, update_interval=update_interval)
        self.target_sysid = target_sysid
        self._get_target: RIDGetter | None = None

    def set_target_getter(self, fn: RIDGetter) -> None:
        """Set the RID lookup function used by this step."""
        self._get_target = fn

    def next_target(self, t: float) -> Target | None:
        """Return the target's latest Remote ID position, if any has arrived."""
        rid = (
            self._get_target(self.target_sysid)
            if self._get_target is not None
            else None
        )
        if rid is None:
            logging.debug(
                f"🎯 Pursuer {self.sysid}: no RID yet for sysid={self.target_sysid}"
            )
            return None
        logging.info(
            f"🎯 Pursuer {self.sysid}: targeting sysid={self.target_sysid}"
            f" at {rid.enu_pos}"
        )
        return rid.enu_pos, None


@Plan.register("PursuitPlan")
class PursuitPlan(Plan):
    """
    Chase another vehicle's broadcast position.

    - **Path:** none in advance; the goal is another vehicle (`target_sysid`).
    - **Steering:** every `update_interval`, Logic reads the target's latest
      Remote ID position and sends it as the new GUIDED target.
    - **Timing:** set by the target: the vehicle heads wherever the target last
      reported itself, at up to `speed`.
    - **End:** never; the run ends at the simulation timeout.

    With `plan_not_before_s`, the vehicle stays on the ground until then (the
    plan's own `not_before_s`, see `Plan`).
    """

    def __init__(
        self,
        name: str,
        target_sysid: int,
        firmware: Firmware,
        speed: float = 3.0,
        takeoff_alt: float = 1.0,
        update_interval: float = 1.0,
        plan_not_before_s: float | None = None,
    ) -> None:
        super().__init__(name=name, not_before_s=plan_not_before_s)
        self.target_sysid = target_sysid

        self.extend(Plan.arm(firmware=firmware, navigation_speed=speed))
        self.add(make_takeoff(altitude=takeoff_alt))

        pursue_action = Action[Step](
            name=Action.Names.FLY, emoji=Action.Names.FLY.emoji
        )
        self._pursue_step = PursueStep(
            name=f"pursue sysid={target_sysid}",
            target_sysid=target_sysid,
            update_interval=update_interval,
        )
        pursue_action.add(self._pursue_step)
        self.add(pursue_action)

        self._spec = PlanSpec(
            plan_class="PursuitPlan",
            kwargs={
                "name": name,
                "target_sysid": target_sysid,
                "speed": speed,
                "takeoff_alt": takeoff_alt,
                "update_interval": update_interval,
                "firmware": firmware,
                "plan_not_before_s": plan_not_before_s,
            },
        )

    def bind_rid_getter(self, fn: RIDGetter) -> None:
        """Inject the RID lookup function provided by the logic process."""
        self._pursue_step.set_target_getter(fn)

    @classmethod
    def from_spec(cls, **kwargs: Any) -> Self:
        """Build PursuitPlan from JSON-serializable arguments."""
        return cls(
            name=kwargs["name"],
            target_sysid=kwargs["target_sysid"],
            speed=kwargs.get("speed", 3.0),
            takeoff_alt=kwargs.get("takeoff_alt", 1.0),
            update_interval=kwargs.get("update_interval", 1.0),
            firmware=kwargs["firmware"],
            plan_not_before_s=kwargs.get("plan_not_before_s"),
        )

"""
The observers' side of the Doppler game, as a GCS controller (`ObserverGame`).

It depends on a `DopplerLocalization` added to the same GCS before it: the
observers chase that UKF's estimate of the spoofer, and the game (re)starts the
UKF when it starts. With `start_on_demand=True` the UKF is idle until then; with
`False` it also tracks before the game (estimates from hovering copters, whose
Doppler shifts are ~0, so not accurate) and is reset at the game start.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, ClassVar, Self

from simulator.control.spec import ControllerSpec
from simulator.localization.game.policy import Case, GameSettings

if TYPE_CHECKING:
    from collections.abc import Mapping

    from simulator.control.base import GCSContext
    from simulator.entities.simgcs import SimGCS
    from simulator.runtime.gcs_game import ObserverGameController


@dataclass(frozen=True)
class ObserverGame(ControllerSpec):
    """
    The observers' side of the game, as a GCS plays it.

    - `case` — which of the four cases is played.
    - `observer_sysids` — the observers (owned by this GCS), in state order;
      they fly `GamePlan(side="observers")`.
    - `spoofer_sysid` — the transmitter whose UKF estimate the observers chase.
    - `fly_not_before_s` / `duration_s` — sim seconds after launch, as `GamePlan`.
    - `settings` — `GameSettings` (same as the spoofer's).
    """

    KIND: ClassVar[str] = "observer_game"

    case: Case
    observer_sysids: list[int]
    spoofer_sysid: int
    fly_not_before_s: float
    duration_s: float
    settings: GameSettings = field(default_factory=GameSettings)

    def to_dict(self) -> dict[str, Any]:
        """Serialize for the GCS config JSON."""
        return {
            "kind": self.KIND,
            "case": self.case.value,
            "observer_sysids": self.observer_sysids,
            "spoofer_sysid": self.spoofer_sysid,
            "fly_not_before_s": self.fly_not_before_s,
            "duration_s": self.duration_s,
            "settings": self.settings.to_dict(),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from `to_dict` output."""
        return cls(
            case=Case(data["case"]),
            observer_sysids=list(data["observer_sysids"]),
            spoofer_sysid=data["spoofer_sysid"],
            fly_not_before_s=data["fly_not_before_s"],
            duration_s=data["duration_s"],
            settings=GameSettings.from_dict(data["settings"]),
        )

    def check(self, gcs: SimGCS) -> None:
        """Own the observers, after a `DopplerLocalization`."""
        from simulator.localization.config import DopplerLocalization

        missing = set(self.observer_sysids) - set(gcs.owned_sysids)
        if missing:
            raise ValueError(
                f"ObserverGame: GCS {gcs.name!r} must own observers {sorted(missing)}"
            )
        before = gcs.controllers[: gcs.controllers.index(self)]
        doppler = [s for s in before if isinstance(s, DopplerLocalization)]
        if not doppler:
            raise ValueError(
                "ObserverGame needs a DopplerLocalization added to the GCS before it"
            )

    def involves(self, sysid: int) -> bool:
        """Return whether `sysid` is one of the observers."""
        return sysid in self.observer_sysids

    def make(self, ctx: GCSContext) -> ObserverGameController:
        """Wire the controller to the GCS's UKF and the observers' command links."""
        from simulator.localization.controller import LocalizationController
        from simulator.localization.doppler import DopplerUKF
        from simulator.runtime.gcs_game import ObserverGameController

        loc = ctx.find(LocalizationController)
        if loc is None or not isinstance(loc.estimator, DopplerUKF):
            raise ValueError("ObserverGame needs a DopplerLocalization before it")
        cmd_conns = {
            sysid: ctx.cmd_conn(sysid, "ObserverGame") for sysid in self.observer_sysids
        }
        logging.info(
            f"🎲 GCS {ctx.name}: steering observers {self.observer_sysids} "
            f"({self.case})"
        )
        return ObserverGameController(
            self, cmd_conns, ctx.gra_origin, loc.estimator, stepped=ctx.seeded
        )

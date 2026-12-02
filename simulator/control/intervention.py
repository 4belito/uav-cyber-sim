"""GCS intervention as a controller: `GCSIntervention` (spec) + its runtime."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, ClassVar, Self

from simulator.control.base import Controller
from simulator.control.spec import ControllerSpec
from simulator.entities.intervention import Intervention

if TYPE_CHECKING:
    from collections.abc import Mapping

    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.control.base import GCSContext
    from simulator.entities.simgcs import SimGCS
    from simulator.runtime.gcs_intervention import InterventionRunner


@dataclass
class GCSIntervention(ControllerSpec):
    """
    The GCS applies `intervention` to vehicle `sysid`: `gcs.add(GCSIntervention(...))`.

    Checked at launch: the GCS must **own** the vehicle — a monitor-only GCS has
    no command link, and letting it configure one would mislead about who
    actually drives the vehicle — and at most one intervention per vehicle. Most
    interventions assume the target flies an `AutoPlan`; see `Intervention` for
    which parts depend on it.
    """

    KIND: ClassVar[str] = "intervention"

    sysid: int
    intervention: Intervention

    def to_dict(self) -> dict[str, Any]:
        """Serialize for the GCS config JSON."""
        return {
            "kind": self.KIND,
            "sysid": self.sysid,
            "intervention": self.intervention.to_dict(),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from `to_dict` output."""
        return cls(
            sysid=int(data["sysid"]),
            intervention=Intervention.from_dict(data["intervention"]),
        )

    def check(self, gcs: SimGCS) -> None:
        """Own the vehicle (only the owner can command it); one intervention each."""
        vehicle = next((v for v in gcs.vehicles if v.sysid == self.sysid), None)
        if vehicle is None:
            raise ValueError(
                f"GCS {gcs.name!r} does not monitor vehicle {self.sysid}; own() it "
                "to intervene on it"
            )
        if vehicle.owner_gcs is not gcs:
            owner = vehicle.owner_gcs.name if vehicle.owner_gcs else "no one"
            raise ValueError(
                f"GCS {gcs.name!r} only monitors vehicle {self.sysid} (owned by "
                f"{owner!r}); only the owner may intervene on it"
            )
        n = sum(
            isinstance(c, GCSIntervention) and c.sysid == self.sysid
            for c in gcs.controllers
        )
        if n > 1:
            raise ValueError(
                f"GCS {gcs.name!r} has {n} interventions on vehicle {self.sysid}; "
                "at most 1"
            )

    def involves(self, sysid: int) -> bool:
        """Return whether this intervenes on `sysid`."""
        return sysid == self.sysid

    def make(self, ctx: GCSContext) -> InterventionController:
        """Build an `InterventionRunner` on the vehicle's command link."""
        from simulator.runtime.gcs_intervention import InterventionRunner

        cmd_conn = ctx.cmd_conn(self.sysid, "intervention")
        runner = InterventionRunner(
            self.sysid, self.intervention, cmd_conn, ctx.gra_origin
        )
        return InterventionController(runner)


class InterventionController(Controller):
    """Drive one `InterventionRunner` from its vehicle's monitor thread."""

    def __init__(self, runner: InterventionRunner) -> None:
        self.runner = runner
        self._watches = frozenset({runner.sysid})

    @property
    def watches(self) -> frozenset[int]:
        """Return the intervened vehicle."""
        return self._watches

    @property
    def tick_interval_s(self) -> float:
        """Return the runner's cadence."""
        return self.runner.tick_interval_s

    def feed(self, sysid: int, msg: mavlink.MAVLink_message) -> None:
        """Pass the vehicle's telemetry to the runner."""
        self.runner.feed(msg)

    def tick(self, sysid: int) -> None:
        """Advance the intervention."""
        self.runner.tick()

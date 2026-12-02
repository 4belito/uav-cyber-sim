"""
GCS controllers: everything a GCS does to or with its vehicles beyond monitoring.

- `ControllerSpec` (`spec`) — what is added to a `SimGCS` (`SimGCS.add`) and
  serialized into the GCS config.
- `Controller`, `GCSContext` (`base`) — the runtime a GCS process builds from it.
- `VehicleCommander` (`simulator.control.commander`) — the command link shared
  by controllers that command vehicles.

Built-in specs: `GCSIntervention` (here), `RSSILocalization` /
`DopplerLocalization` (`simulator.localization`), `ObserverGame`
(`simulator.localization.game.observer`).
"""

from __future__ import annotations

from .base import IDLE_POLL_S, Controller, GCSContext, poll_timeout
from .intervention import GCSIntervention
from .spec import ControllerSpec

__all__ = [
    "IDLE_POLL_S",
    "Controller",
    "ControllerSpec",
    "GCSContext",
    "GCSIntervention",
    "poll_timeout",
]

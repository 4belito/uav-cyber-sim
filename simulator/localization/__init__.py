"""
Remote ID transmitter localization from observer reception reports.

Observers (`SimVehicle.report_rid_rx`) report the RSSI and Doppler shift of
every beacon they hear (`simulator.runtime.vehicle.rx_reporter`). A GCS with
a localization controller below (`SimGCS.add`) turns them into position estimates,
logged to `data/rid_estimates_<gcs>.jsonl`.

Modules:

- `config` — the GCS controller specs: `RSSILocalization`, `DopplerLocalization`
  (`SimGCS.add`).
- `controller` — `LocalizationController`: their runtime in the GCS process.
- `estimate` — shared types: `Reception`, `BeaconEstimator`, `RIDEstimate`.
- `localizer` — `RIDLocalizer`: groups reports per beacon, runs the estimator.
- `rssi` — `RSSIMultilateration` (+ `multilaterate`).
- `doppler` — `DopplerUKF` (+ `UKFSettings`).
- `metrics` — `localization_metrics`: score estimates against the truth.
- `game` — the Doppler localization game (subpackage): model, iLQ solver,
  policies, live re-planning and the observers' GCS controller (`ObserverGame`).
"""

from __future__ import annotations

from .config import DopplerLocalization, LocalizationSpec, RSSILocalization
from .doppler import DopplerUKF, UKFSettings
from .estimate import BeaconEstimator, Reception, RIDEstimate, read_rid_estimates
from .localizer import RIDLocalizer
from .metrics import LocalizationMetrics, localization_metrics
from .rssi import MIN_OBSERVERS, RSSIMultilateration, multilaterate

__all__ = [
    "BeaconEstimator",
    "DopplerLocalization",
    "DopplerUKF",
    "LocalizationMetrics",
    "LocalizationSpec",
    "MIN_OBSERVERS",
    "Reception",
    "RIDEstimate",
    "RIDLocalizer",
    "RSSILocalization",
    "RSSIMultilateration",
    "UKFSettings",
    "localization_metrics",
    "multilaterate",
    "read_rid_estimates",
]

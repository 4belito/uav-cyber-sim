from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass
class Measurement:
    """
    Generic sensor measurement.

    Parameters
    ----------
    observer_id:
        ID of observer that produced the measurement.

    sensor_type:
        Measurement modality, e.g. "rssi", "aoa", "doppler".

    timestamp:
        Measurement time [s].

    value:
        Measurement value.

    variance:
        Measurement variance, if applicable.

    valid:
        Whether the measurement should be used.

    metadata:
        Optional additional information.
    """

    observer_id: str
    sensor_type: str
    timestamp: float
    value: Any

    variance: float | None = None
    valid: bool = True
    metadata: dict[str, Any] | None = None
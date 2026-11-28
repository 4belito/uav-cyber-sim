from __future__ import annotations

import numpy as np

from rid_localization.propagation.log_distance import (
    LogDistancePropagation,
)


class RSSIRangeEstimator:
    """
    Convert RSSI measurements into estimated range using
    the inverse log-distance path-loss model.
    """

    def __init__(
        self,
        propagation_model: LogDistancePropagation,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ):
        self.propagation_model = propagation_model
        self.tx_power_dbm = float(tx_power_dbm)
        self.carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        self.reference_power_dbm = (
            propagation_model.reference_received_power_dbm(
                tx_power_dbm=self.tx_power_dbm,
                carrier_frequency_hz=self.carrier_frequency_hz,
            )
        )

    def estimate_range(
        self,
        rssi_dbm: float,
    ) -> float:
        """
        Estimate transmitter-receiver separation [m].
        """

        if not np.isfinite(rssi_dbm):
            return np.nan

        n = (
            self.propagation_model
            .path_loss_exponent
        )

        d0 = (
            self.propagation_model
            .reference_distance_m
        )

        exponent = (
            self.reference_power_dbm
            - float(rssi_dbm)
        ) / (10.0 * n)

        distance_m = (
            d0 * 10.0**exponent
        )

        return float(distance_m)

    def estimate_ranges(
        self,
        rssi_dbm: np.ndarray,
    ) -> np.ndarray:

        return np.asarray([
            self.estimate_range(value)
            for value in rssi_dbm
        ])
from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.propagation.base import PropagationModel
from rid_localization.sensors.measurement import Measurement


class RSSISensor:
    """
    RSSI measurement model.

    The propagation model determines the physical received power.

    The RSSI sensor represents receiver-side measurement effects
    such as noise, bias, and receiver sensitivity.
    """

    def __init__(
        self,
        propagation_model: PropagationModel,
        measurement_std_db: float = 0.0,
        calibration_bias_db: float = 0.0,
        sensitivity_dbm: float | None = None,
        random_generator: np.random.Generator | None = None,
    ):
        self.propagation_model = propagation_model

        self.measurement_std_db = float(
            measurement_std_db
        )

        self.calibration_bias_db = float(
            calibration_bias_db
        )

        self.sensitivity_dbm = (
            None
            if sensitivity_dbm is None
            else float(sensitivity_dbm)
        )

        if self.measurement_std_db < 0:
            raise ValueError(
                "measurement_std_db cannot be negative"
            )

        self.rng = (
            random_generator
            if random_generator is not None
            else np.random.default_rng()
        )

    def measure(
        self,
        observer_id: str,
        timestamp: float,
        tx_state: VehicleState,
        rx_state: VehicleState,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ) -> Measurement:

        true_received_power_dbm = (
            self.propagation_model.received_power_dbm(
                tx_state=tx_state,
                rx_state=rx_state,
                tx_power_dbm=tx_power_dbm,
                carrier_frequency_hz=carrier_frequency_hz,
            )
        )

        noise_db = 0.0

        if self.measurement_std_db > 0:
            noise_db = float(
                self.rng.normal(
                    loc=0.0,
                    scale=self.measurement_std_db,
                )
            )

        measured_rssi_dbm = (
            true_received_power_dbm
            + self.calibration_bias_db
            + noise_db
        )

        valid = True

        if self.sensitivity_dbm is not None:
            valid = (
                measured_rssi_dbm
                >= self.sensitivity_dbm
            )

        distance_m = float(
            np.linalg.norm(
                rx_state.position
                - tx_state.position
            )
        )

        return Measurement(
            observer_id=observer_id,
            sensor_type="rssi",
            timestamp=float(timestamp),
            value=float(measured_rssi_dbm),
            variance=self.measurement_std_db**2,
            valid=valid,
            metadata={
                "true_received_power_dbm":
                    true_received_power_dbm,
                "distance_m":
                    distance_m,
            },
        )
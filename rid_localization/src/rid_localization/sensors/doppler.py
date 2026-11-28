from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.sensors.measurement import Measurement


SPEED_OF_LIGHT_MPS = 299_792_458.0


class DopplerSensor:
    """
    One-way RF Doppler measurement model.

    Sign convention
    ---------------
    range_rate > 0:
        transmitter/receiver separation is increasing.

    doppler_hz > 0:
        transmitter and receiver are closing.

    Therefore:

        f_D = -range_rate / wavelength

    This is a one-way communications link, NOT a radar
    round-trip measurement.
    """

    def __init__(
        self,
        carrier_frequency_hz: float,
        measurement_std_hz: float = 0.0,
        frequency_bias_hz: float = 0.0,
        random_generator=None,
    ):
        self.carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        self.measurement_std_hz = float(
            measurement_std_hz
        )

        self.frequency_bias_hz = float(
            frequency_bias_hz
        )

        if self.carrier_frequency_hz <= 0:
            raise ValueError(
                "carrier_frequency_hz must be positive"
            )

        if self.measurement_std_hz < 0:
            raise ValueError(
                "measurement_std_hz cannot be negative"
            )

        self.rng = (
            random_generator
            if random_generator is not None
            else np.random.default_rng()
        )

    @property
    def wavelength_m(self) -> float:

        return (
            SPEED_OF_LIGHT_MPS
            / self.carrier_frequency_hz
        )

    def ideal_doppler_hz(
        self,
        tx_state: VehicleState,
        rx_state: VehicleState,
    ) -> float:

        displacement = (
            tx_state.position
            - rx_state.position
        )

        distance = float(
            np.linalg.norm(
                displacement
            )
        )

        if distance <= 0:
            raise ValueError(
                "TX and RX cannot occupy identical positions."
            )

        los_rx_to_tx = (
            displacement
            / distance
        )

        relative_velocity = (
            tx_state.velocity
            - rx_state.velocity
        )

        range_rate_mps = float(
            np.dot(
                relative_velocity,
                los_rx_to_tx,
            )
        )

        doppler_hz = (
            -range_rate_mps
            / self.wavelength_m
        )

        return float(
            doppler_hz
        )

    def measure(
        self,
        observer_id: str,
        timestamp: float,
        tx_state: VehicleState,
        rx_state: VehicleState,
    ) -> Measurement:

        ideal = self.ideal_doppler_hz(
            tx_state=tx_state,
            rx_state=rx_state,
        )

        noise = float(
            self.rng.normal(
                loc=0.0,
                scale=self.measurement_std_hz,
            )
        )

        measured = (
            ideal
            + self.frequency_bias_hz
            + noise
        )

        return Measurement(
            observer_id=observer_id,
            sensor_type="doppler",
            timestamp=float(timestamp),
            value=float(measured),
            variance=(
                self.measurement_std_hz**2
            ),
            valid=True,
            metadata={
                "ideal_doppler_hz": ideal,
                "frequency_bias_hz":
                    self.frequency_bias_hz,
            },
        )
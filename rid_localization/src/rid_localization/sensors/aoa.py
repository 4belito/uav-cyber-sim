from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.sensors.antenna_array import (
    UniformRectangularArray,
    wrap_phase_rad,
)
from rid_localization.sensors.aoa_geometry import (
    direction_from_positions,
    direction_to_azimuth_elevation,
)
from rid_localization.sensors.measurement import (
    Measurement,
)
from rid_localization.utils.rotation import (
    world_to_body,
)


class AoASensor:
    """
    Phase-based planar-array AoA sensor.
    """

    def __init__(
        self,
        antenna_array: UniformRectangularArray,
        carrier_frequency_hz: float,
        phase_noise_std_deg: float = 0.0,
        random_generator=None,
    ):
        self.array = antenna_array

        self.carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        self.phase_noise_std_deg = float(
            phase_noise_std_deg
        )

        if self.phase_noise_std_deg < 0:
            raise ValueError(
                "phase_noise_std_deg cannot be negative"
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
    ) -> Measurement:

        # ------------------------------------------------------
        # True world-frame direction
        # ------------------------------------------------------

        direction_world = (
            direction_from_positions(
                transmitter_position=(
                    tx_state.position
                ),
                receiver_position=(
                    rx_state.position
                ),
            )
        )

        # ------------------------------------------------------
        # Convert into UAV body / array frame
        # ------------------------------------------------------

        direction_body = (
            world_to_body(
                vector_world=direction_world,
                roll=rx_state.roll,
                pitch=rx_state.pitch,
                yaw=rx_state.yaw,
            )
        )

        # ------------------------------------------------------
        # Generate ideal spatial phases
        # ------------------------------------------------------

        true_phases = (
            self.array
            .ideal_relative_phases(
                direction_body=(
                    direction_body
                ),
                carrier_frequency_hz=(
                    self.carrier_frequency_hz
                ),
            )
        )

        # ------------------------------------------------------
        # Phase measurement noise
        # ------------------------------------------------------

        phase_noise_std_rad = (
            np.deg2rad(
                self.phase_noise_std_deg
            )
        )

        noise = self.rng.normal(
            loc=0.0,
            scale=phase_noise_std_rad,
            size=len(true_phases),
        )

        measured_phases = (
            true_phases + noise
        )

        measured_phases = (
            wrap_phase_rad(
                measured_phases
            )
        )

        true_azimuth, true_elevation = (
            direction_to_azimuth_elevation(
                direction_body
            )
        )

        return Measurement(
            observer_id=observer_id,
            sensor_type="aoa_phase",
            timestamp=float(timestamp),
            value=measured_phases,
            variance=phase_noise_std_rad**2,
            valid=True,
            metadata={
                "true_phases_rad":
                    true_phases,

                "true_direction_world":
                    direction_world,

                "true_direction_body":
                    direction_body,

                "true_azimuth_rad":
                    true_azimuth,

                "true_elevation_rad":
                    true_elevation,
            },
        )
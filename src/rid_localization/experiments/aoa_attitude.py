from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from rid_localization.config.factory import build_simulation
from rid_localization.localization.aoa_localizer import AoALocalizer
from rid_localization.metrics.localization import compute_localization_metrics
from rid_localization.sensors.antenna_array import UniformRectangularArray
from rid_localization.sensors.aoa import AoASensor
from rid_localization.sensors.aoa_phase_estimator import PhaseDirectionEstimator


@dataclass
class AoAAttitudeResult:
    attitude_noise_std_deg: float

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    p95_error_m: np.ndarray
    availability: np.ndarray


def run_attitude_condition(
    base_config: dict,
    attitude_noise_std_deg: float,
    phase_noise_std_deg: float,
    n_trials: int,
    base_seed: int,
):

    rmse_3d = []
    rmse_h = []
    rmse_v = []

    p95_error = []
    availability = []

    for trial in range(
        n_trials
    ):

        seed = (
            base_seed + trial
        )

        config = deepcopy(
            base_config
        )

        config["simulation"][
            "random_seed"
        ] = seed

        config["sensor"][
            "phase_noise_std_deg"
        ] = phase_noise_std_deg

        simulation = build_simulation(
            config
        )

        result = simulation.run()

        frequency = float(
            config["radio"][
                "carrier_frequency_hz"
            ]
        )

        wavelength = (
            UniformRectangularArray
            .wavelength_m(
                frequency
            )
        )

        spacing = (
            config["array"][
                "spacing_wavelengths"
            ]
            * wavelength
        )

        antenna_array = (
            UniformRectangularArray(
                rows=config["array"]["rows"],
                columns=config["array"]["columns"],
                spacing_m=spacing,
            )
        )

        sensor = AoASensor(
            antenna_array=antenna_array,
            carrier_frequency_hz=frequency,
            phase_noise_std_deg=(
                phase_noise_std_deg
            ),
            random_generator=(
                np.random.default_rng(
                    seed
                )
            ),
        )

        estimator = (
            PhaseDirectionEstimator(
                antenna_array=antenna_array,
                carrier_frequency_hz=frequency,
            )
        )

        attitude_rng = (
            np.random.default_rng(
                seed + 1_000_000
            )
        )

        attitude_std_rad = (
            np.deg2rad(
                attitude_noise_std_deg
            )
        )

        phase_measurements = {
            observer.vehicle_id: []
            for observer
            in simulation.observers
        }

        # IMPORTANT:
        #
        # These are the attitudes supplied to the
        # localizer, not the true attitudes used by
        # the physical AoA sensor.
        estimated_attitudes = {
            observer.vehicle_id: []
            for observer
            in simulation.observers
        }

        for t in result.time:

            simulation.spoofer.update(
                t
            )

            tx_state = (
                simulation.spoofer.state
            )

            for observer in (
                simulation.observers
            ):

                observer.update(t)

                true_rx_state = (
                    observer.state
                )

                # ------------------------------------------
                # Physical measurement uses TRUE attitude.
                # ------------------------------------------

                measurement = (
                    sensor.measure(
                        observer_id=(
                            observer.vehicle_id
                        ),
                        timestamp=t,
                        tx_state=tx_state,
                        rx_state=(
                            true_rx_state
                        ),
                    )
                )

                phase_measurements[
                    observer.vehicle_id
                ].append(
                    measurement.value
                )

                # ------------------------------------------
                # Navigation system reports imperfect
                # roll/pitch/yaw to the localizer.
                # ------------------------------------------

                attitude_error = (
                    attitude_rng.normal(
                        loc=0.0,
                        scale=attitude_std_rad,
                        size=3,
                    )
                )

                estimated_attitudes[
                    observer.vehicle_id
                ].append(
                    np.array([
                        true_rx_state.roll,
                        true_rx_state.pitch,
                        true_rx_state.yaw,
                    ])
                    + attitude_error
                )

        for observer_id in (
            phase_measurements
        ):

            phase_measurements[
                observer_id
            ] = np.asarray(
                phase_measurements[
                    observer_id
                ]
            )

            estimated_attitudes[
                observer_id
            ] = np.asarray(
                estimated_attitudes[
                    observer_id
                ]
            )

        localizer = AoALocalizer(
            estimator
        )

        localization = (
            localizer.localize(
                simulation_result=result,
                phase_measurements=(
                    phase_measurements
                ),
                observer_attitudes=(
                    estimated_attitudes
                ),
            )
        )

        metrics = (
            compute_localization_metrics(
                result,
                localization,
            )
        )

        rmse_3d.append(
            metrics.rmse_3d_m
        )

        rmse_h.append(
            metrics.rmse_horizontal_m
        )

        rmse_v.append(
            metrics.rmse_vertical_m
        )

        p95_error.append(
            metrics.p95_error_m
        )

        availability.append(
            metrics.availability
        )

    return AoAAttitudeResult(
        attitude_noise_std_deg=(
            attitude_noise_std_deg
        ),

        rmse_3d_m=np.asarray(
            rmse_3d
        ),

        rmse_horizontal_m=np.asarray(
            rmse_h
        ),

        rmse_vertical_m=np.asarray(
            rmse_v
        ),

        p95_error_m=np.asarray(
            p95_error
        ),

        availability=np.asarray(
            availability
        ),
    )
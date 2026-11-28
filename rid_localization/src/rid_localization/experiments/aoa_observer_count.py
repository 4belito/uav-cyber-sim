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
class AoAObserverCountResult:

    num_observers: int

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    median_error_m: np.ndarray
    p95_error_m: np.ndarray

    availability: np.ndarray

    median_condition_number: np.ndarray


def create_observers(
    num_observers: int,
) -> list[dict]:
    """
    Create approximately uniform observer geometry.

    All observers remain below the spoofer so the current
    planar-array +z half-space assumption remains valid.
    """

    observers = []

    for i in range(num_observers):

        angle_deg = (
            360.0
            * i
            / num_observers
        )

        observers.append({
            "id": f"UAV_{i + 1}",

            "trajectory": {
                "type": "circular",

                "center_m": [
                    0.0,
                    0.0,
                    40.0,
                ],

                "radius_m": 180.0,

                "speed_mps": 10.0,

                "initial_angle_deg":
                    angle_deg,

                # Keep the same motion direction so observer
                # count is the principal changed variable.
                "clockwise": False,
            },
        })

    return observers


def run_observer_count_condition(
    base_config: dict,
    num_observers: int,
    phase_noise_std_deg: float,
    n_trials: int,
    base_seed: int,
):

    rmse_3d = []
    rmse_h = []
    rmse_v = []

    median_error = []
    p95_error = []

    availability = []
    median_condition = []

    for trial in range(n_trials):

        seed = (
            base_seed + trial
        )

        config = deepcopy(
            base_config
        )

        config["observers"] = (
            create_observers(
                num_observers
            )
        )

        config["simulation"][
            "random_seed"
        ] = seed

        config["sensor"][
            "phase_noise_std_deg"
        ] = float(
            phase_noise_std_deg
        )

        # ------------------------------------------------------
        # Physical trajectory simulation
        # ------------------------------------------------------

        simulation = build_simulation(
            config
        )

        result = simulation.run()

        # ------------------------------------------------------
        # Array
        # ------------------------------------------------------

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
                rows=config["array"][
                    "rows"
                ],
                columns=config["array"][
                    "columns"
                ],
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

        # ------------------------------------------------------
        # Measurement storage
        # ------------------------------------------------------

        phase_measurements = {
            observer.vehicle_id: []
            for observer
            in simulation.observers
        }

        observer_attitudes = {
            observer.vehicle_id: []
            for observer
            in simulation.observers
        }

        # ------------------------------------------------------
        # Generate phase measurements
        # ------------------------------------------------------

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

                observer.update(
                    t
                )

                rx_state = (
                    observer.state
                )

                measurement = (
                    sensor.measure(
                        observer_id=(
                            observer.vehicle_id
                        ),
                        timestamp=t,
                        tx_state=tx_state,
                        rx_state=rx_state,
                    )
                )

                phase_measurements[
                    observer.vehicle_id
                ].append(
                    measurement.value
                )

                observer_attitudes[
                    observer.vehicle_id
                ].append([
                    rx_state.roll,
                    rx_state.pitch,
                    rx_state.yaw,
                ])

        # ------------------------------------------------------
        # Convert histories to arrays
        # ------------------------------------------------------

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

            observer_attitudes[
                observer_id
            ] = np.asarray(
                observer_attitudes[
                    observer_id
                ]
            )

        # ------------------------------------------------------
        # Localization
        # ------------------------------------------------------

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
                    observer_attitudes
                ),
            )
        )

        metrics = (
            compute_localization_metrics(
                result,
                localization,
            )
        )

        # ------------------------------------------------------
        # Geometry condition number
        # ------------------------------------------------------

        finite_condition = (
            localization
            .condition_number[
                np.isfinite(
                    localization
                    .condition_number
                )
            ]
        )

        if len(finite_condition):

            condition_value = float(
                np.median(
                    finite_condition
                )
            )

        else:

            condition_value = np.inf

        # ------------------------------------------------------
        # Store trial
        # ------------------------------------------------------

        rmse_3d.append(
            metrics.rmse_3d_m
        )

        rmse_h.append(
            metrics.rmse_horizontal_m
        )

        rmse_v.append(
            metrics.rmse_vertical_m
        )

        median_error.append(
            metrics.median_error_m
        )

        p95_error.append(
            metrics.p95_error_m
        )

        availability.append(
            metrics.availability
        )

        median_condition.append(
            condition_value
        )

    return AoAObserverCountResult(
        num_observers=(
            num_observers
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

        median_error_m=np.asarray(
            median_error
        ),

        p95_error_m=np.asarray(
            p95_error
        ),

        availability=np.asarray(
            availability
        ),

        median_condition_number=np.asarray(
            median_condition
        ),
    )
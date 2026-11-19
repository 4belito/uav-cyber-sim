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
class AoAPhaseNoiseResult:
    phase_noise_std_deg: float

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    median_position_error_m: np.ndarray
    p95_position_error_m: np.ndarray

    mean_bearing_error_deg: np.ndarray
    p95_bearing_error_deg: np.ndarray

    availability: np.ndarray


def angular_error_deg(
    direction_a: np.ndarray,
    direction_b: np.ndarray,
) -> float:

    a = direction_a / np.linalg.norm(direction_a)
    b = direction_b / np.linalg.norm(direction_b)

    cosine = np.clip(
        np.dot(a, b),
        -1.0,
        1.0,
    )

    return float(
        np.rad2deg(
            np.arccos(cosine)
        )
    )


def run_single_trial(
    base_config: dict,
    phase_noise_std_deg: float,
    random_seed: int,
):
    """
    Run one complete phase-noise AoA localization trial.
    """

    config = deepcopy(base_config)

    config["simulation"]["random_seed"] = int(
        random_seed
    )

    config["sensor"]["phase_noise_std_deg"] = float(
        phase_noise_std_deg
    )

    simulation = build_simulation(
        config
    )

    simulation_result = simulation.run()

    frequency = float(
        config["radio"]["carrier_frequency_hz"]
    )

    wavelength = (
        UniformRectangularArray.wavelength_m(
            frequency
        )
    )

    spacing = (
        config["array"]["spacing_wavelengths"]
        * wavelength
    )

    antenna_array = UniformRectangularArray(
        rows=config["array"]["rows"],
        columns=config["array"]["columns"],
        spacing_m=spacing,
    )

    aoa_sensor = AoASensor(
        antenna_array=antenna_array,
        carrier_frequency_hz=frequency,
        phase_noise_std_deg=phase_noise_std_deg,
        random_generator=np.random.default_rng(
            random_seed
        ),
    )

    phase_estimator = PhaseDirectionEstimator(
        antenna_array=antenna_array,
        carrier_frequency_hz=frequency,
    )

    phase_measurements = {
        observer_id: []
        for observer_id
        in simulation_result.observer_positions
    }

    observer_attitudes = {
        observer_id: []
        for observer_id
        in simulation_result.observer_positions
    }

    bearing_errors = []

    # ----------------------------------------------------------
    # Generate physical phase measurements
    # ----------------------------------------------------------

    for k, time_value in enumerate(
        simulation_result.time
    ):

        simulation.spoofer.update(
            time_value
        )

        tx_state = simulation.spoofer.state

        for observer in simulation.observers:

            observer.update(
                time_value
            )

            rx_state = observer.state

            measurement = aoa_sensor.measure(
                observer_id=observer.vehicle_id,
                timestamp=time_value,
                tx_state=tx_state,
                rx_state=rx_state,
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

            # ----------------------------------------------
            # Measurement-level bearing error
            # ----------------------------------------------

            try:

                estimated_direction = (
                    phase_estimator
                    .estimate_direction(
                        measurement.value
                    )
                )

                true_direction = (
                    measurement.metadata[
                        "true_direction_body"
                    ]
                )

                bearing_errors.append(
                    angular_error_deg(
                        true_direction,
                        estimated_direction,
                    )
                )

            except ValueError:

                # Physically inconsistent noisy estimate.
                # Treat it as unavailable for bearing-error
                # statistics rather than crashing the trial.
                pass

    for observer_id in phase_measurements:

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

    # ----------------------------------------------------------
    # Localize
    # ----------------------------------------------------------

    localizer = AoALocalizer(
        phase_estimator
    )

    localization = localizer.localize(
        simulation_result=simulation_result,
        phase_measurements=phase_measurements,
        observer_attitudes=observer_attitudes,
    )

    metrics = compute_localization_metrics(
        simulation_result=simulation_result,
        localization_result=localization,
    )

    bearing_errors = np.asarray(
        bearing_errors,
        dtype=float,
    )

    if len(bearing_errors):

        mean_bearing_error = float(
            np.mean(bearing_errors)
        )

        p95_bearing_error = float(
            np.percentile(
                bearing_errors,
                95,
            )
        )

    else:

        mean_bearing_error = np.nan
        p95_bearing_error = np.nan

    return (
        metrics,
        mean_bearing_error,
        p95_bearing_error,
    )


def run_phase_noise_condition(
    base_config: dict,
    phase_noise_std_deg: float,
    n_trials: int,
    base_seed: int,
) -> AoAPhaseNoiseResult:

    rmse_3d = []
    rmse_h = []
    rmse_v = []

    median_error = []
    p95_error = []

    mean_bearing_error = []
    p95_bearing_error = []

    availability = []

    for trial in range(n_trials):

        (
            metrics,
            bearing_mean,
            bearing_p95,
        ) = run_single_trial(
            base_config=base_config,
            phase_noise_std_deg=phase_noise_std_deg,
            random_seed=base_seed + trial,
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

        median_error.append(
            metrics.median_error_m
        )

        p95_error.append(
            metrics.p95_error_m
        )

        mean_bearing_error.append(
            bearing_mean
        )

        p95_bearing_error.append(
            bearing_p95
        )

        availability.append(
            metrics.availability
        )

    return AoAPhaseNoiseResult(
        phase_noise_std_deg=float(
            phase_noise_std_deg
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

        median_position_error_m=np.asarray(
            median_error
        ),

        p95_position_error_m=np.asarray(
            p95_error
        ),

        mean_bearing_error_deg=np.asarray(
            mean_bearing_error
        ),

        p95_bearing_error_deg=np.asarray(
            p95_bearing_error
        ),

        availability=np.asarray(
            availability
        ),
    )
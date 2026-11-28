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
class AoAGeometryResult:
    name: str

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    median_error_m: np.ndarray
    p95_error_m: np.ndarray

    availability: np.ndarray

    median_condition_number: np.ndarray
    max_condition_number: np.ndarray


def set_aoa_geometry(
    config: dict,
    geometry_name: str,
) -> None:
    """
    Configure observer trajectories for one AoA geometry.

    All arrays remain below the spoofer so the current +z
    planar-array half-space assumption remains valid.
    """

    if geometry_name == "good":

        angles = [
            0.0,
            120.0,
            240.0,
        ]

        radii = [
            180.0,
            180.0,
            180.0,
        ]

    elif geometry_name == "same_side":

        angles = [
            -30.0,
            0.0,
            30.0,
        ]

        radii = [
            180.0,
            180.0,
            180.0,
        ]

    elif geometry_name == "clustered":

        angles = [
            0.0,
            10.0,
            20.0,
        ]

        radii = [
            170.0,
            180.0,
            190.0,
        ]

    elif geometry_name == "near_collinear":

        # Stationary observer geometry.
        positions = [
            [-180.0, 0.0, 40.0],
            [0.0, 2.0, 40.0],
            [180.0, -2.0, 40.0],
        ]

        config["observers"] = []

        for index, position in enumerate(
            positions
        ):

            config["observers"].append({
                "id": f"UAV_{index + 1}",
                "trajectory": {
                    "type": "stationary",
                    "position_m": position,
                },
            })

        return

    else:

        raise ValueError(
            f"Unknown AoA geometry: {geometry_name}"
        )

    config["observers"] = []

    for index, (
        angle,
        radius,
    ) in enumerate(
        zip(
            angles,
            radii,
        )
    ):

        config["observers"].append({
            "id": f"UAV_{index + 1}",

            "trajectory": {
                "type": "circular",

                "center_m": [
                    0.0,
                    0.0,
                    40.0,
                ],

                "radius_m": radius,

                "speed_mps": 10.0,

                "initial_angle_deg": angle,

                "clockwise": False,
            },
        })


def run_aoa_geometry_trial(
    base_config: dict,
    geometry_name: str,
    phase_noise_std_deg: float,
    random_seed: int,
):
    """
    Run one AoA geometry trial.
    """

    config = deepcopy(
        base_config
    )

    config["simulation"][
        "random_seed"
    ] = int(
        random_seed
    )

    config["sensor"][
        "phase_noise_std_deg"
    ] = float(
        phase_noise_std_deg
    )

    set_aoa_geometry(
        config,
        geometry_name,
    )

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
                random_seed
            )
        ),
    )

    estimator = (
        PhaseDirectionEstimator(
            antenna_array=antenna_array,
            carrier_frequency_hz=frequency,
        )
    )

    phase_measurements = {
        observer.vehicle_id: []
        for observer in simulation.observers
    }

    observer_attitudes = {
        observer.vehicle_id: []
        for observer in simulation.observers
    }

    for k, t in enumerate(
        result.time
    ):

        simulation.spoofer.update(t)

        tx_state = (
            simulation.spoofer.state
        )

        for observer in (
            simulation.observers
        ):

            observer.update(t)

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

        median_condition = float(
            np.median(
                finite_condition
            )
        )

        max_condition = float(
            np.max(
                finite_condition
            )
        )

    else:

        median_condition = np.inf
        max_condition = np.inf

    return (
        metrics,
        median_condition,
        max_condition,
    )


def run_aoa_geometry_condition(
    base_config: dict,
    geometry_name: str,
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

    condition_median = []
    condition_max = []

    for trial in range(
        n_trials
    ):

        (
            metrics,
            cond_med,
            cond_max,
        ) = run_aoa_geometry_trial(
            base_config=base_config,
            geometry_name=geometry_name,
            phase_noise_std_deg=(
                phase_noise_std_deg
            ),
            random_seed=(
                base_seed + trial
            ),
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

        availability.append(
            metrics.availability
        )

        condition_median.append(
            cond_med
        )

        condition_max.append(
            cond_max
        )

    return AoAGeometryResult(
        name=geometry_name,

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
            condition_median
        ),

        max_condition_number=np.asarray(
            condition_max
        ),
    )
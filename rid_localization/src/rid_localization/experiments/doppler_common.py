from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.localization.doppler_batch import (
    DopplerBatchLocalizer,
)
from rid_localization.sensors.doppler import (
    DopplerSensor,
)


@dataclass
class DopplerTrialResult:

    position_rmse_m: float
    horizontal_rmse_m: float
    vertical_rmse_m: float

    velocity_error_mps: float

    median_position_error_m: float
    p95_position_error_m: float

    residual_rmse_hz: float

    condition_number: float

    valid: bool


def generate_doppler_measurements(
    simulation,
    result,
    measurement_std_hz: float,
    frequency_bias_hz: float,
    random_seed: int,
):

    sensor = DopplerSensor(
        carrier_frequency_hz=(
            simulation
            .carrier_frequency_hz
        ),
        measurement_std_hz=(
            measurement_std_hz
        ),
        frequency_bias_hz=(
            frequency_bias_hz
        ),
        random_generator=(
            np.random.default_rng(
                random_seed
            )
        ),
    )

    measurements = {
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

            observer.update(
                t
            )

            measurement = (
                sensor.measure(
                    observer_id=(
                        observer.vehicle_id
                    ),
                    timestamp=t,
                    tx_state=tx_state,
                    rx_state=(
                        observer.state
                    ),
                )
            )

            measurements[
                observer.vehicle_id
            ].append(
                measurement.value
            )

    return {
        key: np.asarray(
            value,
            dtype=float,
        )
        for key, value
        in measurements.items()
    }


def flatten_batch_data(
    result,
    doppler_measurements,
):

    times = []
    positions = []
    velocities = []
    measurements = []

    for observer_id in (
        result.observer_positions
    ):

        for k, t in enumerate(
            result.time
        ):

            times.append(
                t
            )

            positions.append(
                result
                .observer_positions[
                    observer_id
                ][k]
            )

            velocities.append(
                result
                .observer_velocities[
                    observer_id
                ][k]
            )

            measurements.append(
                doppler_measurements[
                    observer_id
                ][k]
            )

    return (
        np.asarray(
            times,
            dtype=float,
        ),
        np.asarray(
            positions,
            dtype=float,
        ),
        np.asarray(
            velocities,
            dtype=float,
        ),
        np.asarray(
            measurements,
            dtype=float,
        ),
    )


def evaluate_state(
    result,
    estimated_state,
):

    p0 = estimated_state[:3]
    velocity = estimated_state[3:]

    estimated_positions = (
        p0[None, :]
        + result.time[:, None]
        * velocity[None, :]
    )

    truth = (
        result.spoofer_positions
    )

    error_vector = (
        estimated_positions
        - truth
    )

    position_error = np.linalg.norm(
        error_vector,
        axis=1,
    )

    horizontal_error = np.linalg.norm(
        error_vector[:, :2],
        axis=1,
    )

    vertical_error = np.abs(
        error_vector[:, 2]
    )

    true_velocity = (
        result
        .spoofer_velocities[
            0
        ]
    )

    velocity_error = float(
        np.linalg.norm(
            velocity
            - true_velocity
        )
    )

    return {
        "position_rmse_m":
            float(
                np.sqrt(
                    np.mean(
                        position_error**2
                    )
                )
            ),

        "horizontal_rmse_m":
            float(
                np.sqrt(
                    np.mean(
                        horizontal_error**2
                    )
                )
            ),

        "vertical_rmse_m":
            float(
                np.sqrt(
                    np.mean(
                        vertical_error**2
                    )
                )
            ),

        "velocity_error_mps":
            velocity_error,

        "median_position_error_m":
            float(
                np.median(
                    position_error
                )
            ),

        "p95_position_error_m":
            float(
                np.percentile(
                    position_error,
                    95,
                )
            ),
    }


def run_doppler_trial(
    config: dict,
    measurement_std_hz: float,
    frequency_bias_hz: float,
    random_seed: int,
    initial_position_error_m: float = 30.0,
    initial_velocity_error_mps: float = 2.0,
):

    config = deepcopy(
        config
    )

    config["simulation"][
        "random_seed"
    ] = int(
        random_seed
    )

    simulation = build_simulation(
        config
    )

    result = simulation.run()

    doppler = (
        generate_doppler_measurements(
            simulation=simulation,
            result=result,
            measurement_std_hz=(
                measurement_std_hz
            ),
            frequency_bias_hz=(
                frequency_bias_hz
            ),
            random_seed=(
                random_seed
            ),
        )
    )

    (
        times,
        observer_positions,
        observer_velocities,
        measurements,
    ) = flatten_batch_data(
        result,
        doppler,
    )

    # ----------------------------------------------------------
    # Initial estimate
    #
    # This is deliberately perturbed from truth so that the
    # optimizer is not initialized at the solution.
    # ----------------------------------------------------------

    rng = np.random.default_rng(
        random_seed + 10_000_000
    )

    initial_state = np.concatenate([
        (
            result.spoofer_positions[0]
            + rng.normal(
                0.0,
                initial_position_error_m,
                size=3,
            )
        ),
        (
            result.spoofer_velocities[0]
            + rng.normal(
                0.0,
                initial_velocity_error_mps,
                size=3,
            )
        ),
    ])

    estimator = (
        DopplerBatchLocalizer(
            carrier_frequency_hz=(
                simulation
                .carrier_frequency_hz
            )
        )
    )

    solution = estimator.estimate(
        times=times,
        observer_positions=(
            observer_positions
        ),
        observer_velocities=(
            observer_velocities
        ),
        doppler_hz=measurements,
        initial_state=initial_state,
    )

    if not solution.valid:

        return DopplerTrialResult(
            position_rmse_m=np.nan,
            horizontal_rmse_m=np.nan,
            vertical_rmse_m=np.nan,
            velocity_error_mps=np.nan,
            median_position_error_m=np.nan,
            p95_position_error_m=np.nan,
            residual_rmse_hz=np.nan,
            condition_number=np.inf,
            valid=False,
        )

    metrics = evaluate_state(
        result,
        solution.state,
    )

    return DopplerTrialResult(
        position_rmse_m=(
            metrics[
                "position_rmse_m"
            ]
        ),

        horizontal_rmse_m=(
            metrics[
                "horizontal_rmse_m"
            ]
        ),

        vertical_rmse_m=(
            metrics[
                "vertical_rmse_m"
            ]
        ),

        velocity_error_mps=(
            metrics[
                "velocity_error_mps"
            ]
        ),

        median_position_error_m=(
            metrics[
                "median_position_error_m"
            ]
        ),

        p95_position_error_m=(
            metrics[
                "p95_position_error_m"
            ]
        ),

        residual_rmse_hz=(
            solution
            .residual_rmse_hz
        ),

        condition_number=(
            solution
            .condition_number
        ),

        valid=True,
    )


def summarize_trials(
    trials,
):

    def values(
        attribute,
    ):

        return np.asarray([
            getattr(
                trial,
                attribute,
            )
            for trial in trials
            if trial.valid
        ])

    availability = (
        np.mean([
            trial.valid
            for trial in trials
        ])
    )

    summary = {
        "availability":
            float(
                availability
            )
    }

    attributes = [
        "position_rmse_m",
        "horizontal_rmse_m",
        "vertical_rmse_m",
        "velocity_error_mps",
        "median_position_error_m",
        "p95_position_error_m",
        "residual_rmse_hz",
        "condition_number",
    ]

    for attribute in attributes:

        data = values(
            attribute
        )

        if len(data):

            summary[
                f"{attribute}_mean"
            ] = float(
                np.nanmean(
                    data
                )
            )

            summary[
                f"{attribute}_std"
            ] = float(
                np.nanstd(
                    data
                )
            )

        else:

            summary[
                f"{attribute}_mean"
            ] = np.nan

            summary[
                f"{attribute}_std"
            ] = np.nan

    return summary
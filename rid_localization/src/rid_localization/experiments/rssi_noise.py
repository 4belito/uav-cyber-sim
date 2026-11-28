from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.localization.rssi_localizer import (
    RSSILocalizer,
)
from rid_localization.localization.rssi_range import (
    RSSIRangeEstimator,
)
from rid_localization.metrics.localization import (
    compute_localization_metrics,
)


@dataclass
class RSSINoiseConditionResult:
    """
    Aggregated results for one RSSI noise level.
    """

    noise_std_db: float

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    median_error_m: np.ndarray
    p95_error_m: np.ndarray
    max_error_m: np.ndarray

    availability: np.ndarray


def run_single_trial(
    base_config: dict,
    noise_std_db: float,
    random_seed: int,
):
    """
    Run one RSSI localization trial.
    """

    config = deepcopy(
        base_config
    )

    config[
        "simulation"
    ][
        "random_seed"
    ] = int(random_seed)

    config[
        "sensors"
    ][
        "rssi"
    ][
        "measurement_std_db"
    ] = float(noise_std_db)

    simulation = build_simulation(
        config
    )

    simulation_result = (
        simulation.run()
    )

    range_estimator = (
        RSSIRangeEstimator(
            propagation_model=(
                simulation
                .rssi_sensor
                .propagation_model
            ),
            tx_power_dbm=(
                simulation.tx_power_dbm
            ),
            carrier_frequency_hz=(
                simulation
                .carrier_frequency_hz
            ),
        )
    )

    localizer = RSSILocalizer(
        range_estimator=range_estimator
    )

    localization_result = (
        localizer.localize(
            simulation_result
        )
    )

    metrics = (
        compute_localization_metrics(
            simulation_result=(
                simulation_result
            ),
            localization_result=(
                localization_result
            ),
        )
    )

    return metrics


def run_noise_condition(
    base_config: dict,
    noise_std_db: float,
    n_trials: int,
    base_seed: int,
) -> RSSINoiseConditionResult:

    rmse_3d = []
    rmse_horizontal = []
    rmse_vertical = []

    median_error = []
    p95_error = []
    max_error = []

    availability = []

    for trial in range(n_trials):

        seed = (
            base_seed
            + trial
        )

        metrics = run_single_trial(
            base_config=base_config,
            noise_std_db=noise_std_db,
            random_seed=seed,
        )

        rmse_3d.append(
            metrics.rmse_3d_m
        )

        rmse_horizontal.append(
            metrics.rmse_horizontal_m
        )

        rmse_vertical.append(
            metrics.rmse_vertical_m
        )

        median_error.append(
            metrics.median_error_m
        )

        p95_error.append(
            metrics.p95_error_m
        )

        max_error.append(
            metrics.max_error_m
        )

        availability.append(
            metrics.availability
        )

    return RSSINoiseConditionResult(
        noise_std_db=float(
            noise_std_db
        ),

        rmse_3d_m=np.asarray(
            rmse_3d
        ),

        rmse_horizontal_m=np.asarray(
            rmse_horizontal
        ),

        rmse_vertical_m=np.asarray(
            rmse_vertical
        ),

        median_error_m=np.asarray(
            median_error
        ),

        p95_error_m=np.asarray(
            p95_error
        ),

        max_error_m=np.asarray(
            max_error
        ),

        availability=np.asarray(
            availability
        ),
    )
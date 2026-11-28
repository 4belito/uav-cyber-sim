from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from rid_localization.config.factory import build_simulation
from rid_localization.localization.rssi_localizer import RSSILocalizer
from rid_localization.localization.rssi_range import RSSIRangeEstimator
from rid_localization.metrics.localization import compute_localization_metrics


@dataclass
class GeometryConditionResult:
    name: str

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    median_error_m: np.ndarray
    p95_error_m: np.ndarray
    max_error_m: np.ndarray

    availability: np.ndarray

    median_condition_number: np.ndarray
    max_condition_number: np.ndarray


def set_geometry(
    config: dict,
    geometry_name: str,
) -> None:

    observers = config["observers"]

    if len(observers) != 4:
        raise ValueError(
            "Geometry experiment expects exactly 4 observers."
        )

    if geometry_name == "good_3d":

        definitions = [
            {
                "center_m": [0, 0, 100],
                "radius_m": 180,
                "speed_mps": 10,
                "initial_angle_deg": 0,
                "clockwise": False,
            },
            {
                "center_m": [0, 0, 120],
                "radius_m": 180,
                "speed_mps": 10,
                "initial_angle_deg": 120,
                "clockwise": False,
            },
            {
                "center_m": [0, 0, 140],
                "radius_m": 180,
                "speed_mps": 10,
                "initial_angle_deg": 240,
                "clockwise": False,
            },
            {
                "center_m": [0, 0, 60],
                "radius_m": 120,
                "speed_mps": 8,
                "initial_angle_deg": 60,
                "clockwise": True,
            },
        ]

    elif geometry_name == "same_altitude":

        definitions = [
            {
                "center_m": [0, 0, 100],
                "radius_m": 180,
                "speed_mps": 10,
                "initial_angle_deg": angle,
                "clockwise": False,
            }
            for angle in [0, 90, 180, 270]
        ]

    elif geometry_name == "clustered":

        # Observers occupy a relatively narrow angular sector.
        definitions = [
            {
                "center_m": [0, 0, altitude],
                "radius_m": 180,
                "speed_mps": 10,
                "initial_angle_deg": angle,
                "clockwise": False,
            }
            for angle, altitude in zip(
                [0, 12, 24, 36],
                [90, 100, 110, 120],
            )
        ]

    elif geometry_name == "near_collinear":

        # Stationary observers arranged approximately along x.
        positions = [
            [-180, 0, 100],
            [-60, 3, 102],
            [60, -3, 98],
            [180, 2, 101],
        ]

        for observer, position in zip(
            observers,
            positions,
        ):
            observer["trajectory"] = {
                "type": "stationary",
                "position_m": position,
            }

        return

    else:
        raise ValueError(
            f"Unknown geometry: {geometry_name}"
        )

    for observer, definition in zip(
        observers,
        definitions,
    ):
        observer["trajectory"] = {
            "type": "circular",
            **definition,
        }


def run_geometry_trial(
    base_config: dict,
    geometry_name: str,
    noise_std_db: float,
    random_seed: int,
):

    config = deepcopy(base_config)

    config["simulation"]["random_seed"] = (
        int(random_seed)
    )

    config["sensors"]["rssi"][
        "measurement_std_db"
    ] = float(noise_std_db)

    set_geometry(
        config,
        geometry_name,
    )

    simulation = build_simulation(config)

    result = simulation.run()

    range_estimator = RSSIRangeEstimator(
        propagation_model=(
            simulation.rssi_sensor.propagation_model
        ),
        tx_power_dbm=simulation.tx_power_dbm,
        carrier_frequency_hz=(
            simulation.carrier_frequency_hz
        ),
    )

    localizer = RSSILocalizer(
        range_estimator
    )

    localization = localizer.localize(
        result
    )

    metrics = compute_localization_metrics(
        result,
        localization,
    )

    finite_condition = (
        localization.condition_number[
            np.isfinite(
                localization.condition_number
            )
        ]
    )

    if len(finite_condition):

        median_condition = float(
            np.median(finite_condition)
        )

        max_condition = float(
            np.max(finite_condition)
        )

    else:

        median_condition = np.inf
        max_condition = np.inf

    return (
        metrics,
        median_condition,
        max_condition,
    )


def run_geometry_condition(
    base_config: dict,
    geometry_name: str,
    noise_std_db: float,
    n_trials: int,
    base_seed: int,
):

    rmse_3d = []
    rmse_h = []
    rmse_v = []

    median_error = []
    p95_error = []
    max_error = []

    availability = []

    median_condition = []
    max_condition = []

    for trial in range(n_trials):

        metrics, condition_med, condition_max = (
            run_geometry_trial(
                base_config=base_config,
                geometry_name=geometry_name,
                noise_std_db=noise_std_db,
                random_seed=base_seed + trial,
            )
        )

        rmse_3d.append(metrics.rmse_3d_m)
        rmse_h.append(metrics.rmse_horizontal_m)
        rmse_v.append(metrics.rmse_vertical_m)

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

        median_condition.append(
            condition_med
        )

        max_condition.append(
            condition_max
        )

    return GeometryConditionResult(
        name=geometry_name,

        rmse_3d_m=np.asarray(rmse_3d),
        rmse_horizontal_m=np.asarray(rmse_h),
        rmse_vertical_m=np.asarray(rmse_v),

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

        median_condition_number=np.asarray(
            median_condition
        ),

        max_condition_number=np.asarray(
            max_condition
        ),
    )
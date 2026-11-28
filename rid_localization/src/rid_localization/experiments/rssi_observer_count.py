from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from rid_localization.config.factory import build_simulation
from rid_localization.localization.rssi_localizer import RSSILocalizer
from rid_localization.localization.rssi_range import RSSIRangeEstimator
from rid_localization.metrics.localization import compute_localization_metrics


@dataclass
class ObserverCountResult:
    num_observers: int

    rmse_3d_m: np.ndarray
    rmse_horizontal_m: np.ndarray
    rmse_vertical_m: np.ndarray

    mean_error_m: np.ndarray
    median_error_m: np.ndarray
    p95_error_m: np.ndarray
    max_error_m: np.ndarray

    availability: np.ndarray

    median_condition_number: np.ndarray
    p95_condition_number: np.ndarray
    max_condition_number: np.ndarray


# ==============================================================
# Master observer geometry
# ==============================================================

def create_master_observers() -> dict[str, dict]:
    """
    Create one fixed, geometrically diverse 8-UAV formation.

    All observer-count conditions are subsets of this same
    master geometry.

    This is important: increasing N now ADDS observers instead
    of completely redesigning the geometry.
    """

    definitions = [
        # ID       angle   altitude   radius   direction
        ("UAV_1",    0.0,    60.0,   180.0,   False),
        ("UAV_2",   45.0,   115.0,   165.0,   True),
        ("UAV_3",   90.0,   145.0,   190.0,   False),
        ("UAV_4",  135.0,    80.0,   175.0,   True),
        ("UAV_5",  180.0,   130.0,   185.0,   False),
        ("UAV_6",  225.0,    70.0,   170.0,   True),
        ("UAV_7",  270.0,   150.0,   195.0,   False),
        ("UAV_8",  315.0,   100.0,   180.0,   True),
    ]

    observers = {}

    for (
        observer_id,
        angle_deg,
        altitude_m,
        radius_m,
        clockwise,
    ) in definitions:

        observers[observer_id] = {
            "id": observer_id,

            "trajectory": {
                "type": "circular",

                "center_m": [
                    0.0,
                    0.0,
                    altitude_m,
                ],

                "radius_m": radius_m,

                "speed_mps": 10.0,

                "initial_angle_deg":
                    angle_deg,

                "clockwise":
                    clockwise,
            },
        }

    return observers


# ==============================================================
# Nested subsets
# ==============================================================

def observer_subset(
    num_observers: int,
) -> list[dict]:
    """
    Return a nested subset of the fixed master formation.

    N=4 is the baseline geometry.

    Additional observer-count conditions retain the existing
    observers and add new information.

    Sets:

        N=4: 1,3,5,7
        N=5: 1,3,5,7 + 2
        N=6: 1,3,5,7 + 2,6
        N=8: all observers
    """

    master = create_master_observers()

    subsets = {
        4: [
            "UAV_1",
            "UAV_3",
            "UAV_5",
            "UAV_7",
        ],

        5: [
            "UAV_1",
            "UAV_3",
            "UAV_5",
            "UAV_7",
            "UAV_2",
        ],

        6: [
            "UAV_1",
            "UAV_3",
            "UAV_5",
            "UAV_7",
            "UAV_2",
            "UAV_6",
        ],

        8: [
            "UAV_1",
            "UAV_2",
            "UAV_3",
            "UAV_4",
            "UAV_5",
            "UAV_6",
            "UAV_7",
            "UAV_8",
        ],
    }

    if num_observers not in subsets:
        raise ValueError(
            "Supported observer counts are "
            "4, 5, 6, and 8."
        )

    return [
        deepcopy(
            master[observer_id]
        )
        for observer_id
        in subsets[num_observers]
    ]


# ==============================================================
# One Monte Carlo trial
# ==============================================================

def run_single_trial(
    base_config: dict,
    num_observers: int,
    noise_std_db: float,
    random_seed: int,
):
    """
    Run one RSSI localization trial for a fixed observer count.
    """

    config = deepcopy(
        base_config
    )

    # ----------------------------------------------------------
    # Observer geometry
    # ----------------------------------------------------------

    config["observers"] = (
        observer_subset(
            num_observers
        )
    )

    # ----------------------------------------------------------
    # Random seed / RSSI uncertainty
    # ----------------------------------------------------------

    config["simulation"][
        "random_seed"
    ] = int(
        random_seed
    )

    config["sensors"]["rssi"][
        "measurement_std_db"
    ] = float(
        noise_std_db
    )

    # ----------------------------------------------------------
    # Simulation
    # ----------------------------------------------------------

    simulation = build_simulation(
        config
    )

    simulation_result = (
        simulation.run()
    )

    # ----------------------------------------------------------
    # RSSI -> range
    # ----------------------------------------------------------

    range_estimator = (
        RSSIRangeEstimator(
            propagation_model=(
                simulation
                .rssi_sensor
                .propagation_model
            ),

            tx_power_dbm=(
                simulation
                .tx_power_dbm
            ),

            carrier_frequency_hz=(
                simulation
                .carrier_frequency_hz
            ),
        )
    )

    # ----------------------------------------------------------
    # Multilateration
    # ----------------------------------------------------------

    localizer = RSSILocalizer(
        range_estimator
    )

    localization = (
        localizer.localize(
            simulation_result
        )
    )

    # ----------------------------------------------------------
    # Accuracy metrics
    # ----------------------------------------------------------

    metrics = (
        compute_localization_metrics(
            simulation_result,
            localization,
        )
    )

    # ----------------------------------------------------------
    # Geometry conditioning
    # ----------------------------------------------------------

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

        p95_condition = float(
            np.percentile(
                finite_condition,
                95,
            )
        )

        max_condition = float(
            np.max(
                finite_condition
            )
        )

    else:

        median_condition = np.inf
        p95_condition = np.inf
        max_condition = np.inf

    return (
        metrics,
        median_condition,
        p95_condition,
        max_condition,
    )


# ==============================================================
# One observer-count condition
# ==============================================================

def run_observer_count_condition(
    base_config: dict,
    num_observers: int,
    noise_std_db: float,
    n_trials: int,
    base_seed: int,
):

    rmse_3d = []
    rmse_h = []
    rmse_v = []

    mean_error = []
    median_error = []
    p95_error = []
    max_error = []

    availability = []

    condition_median = []
    condition_p95 = []
    condition_max = []

    for trial in range(
        n_trials
    ):

        (
            metrics,
            cond_median,
            cond_p95,
            cond_max,
        ) = run_single_trial(
            base_config=base_config,
            num_observers=num_observers,
            noise_std_db=noise_std_db,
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

        mean_error.append(
            metrics.mean_error_m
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

        condition_median.append(
            cond_median
        )

        condition_p95.append(
            cond_p95
        )

        condition_max.append(
            cond_max
        )

    return ObserverCountResult(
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

        mean_error_m=np.asarray(
            mean_error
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

        median_condition_number=np.asarray(
            condition_median
        ),

        p95_condition_number=np.asarray(
            condition_p95
        ),

        max_condition_number=np.asarray(
            condition_max
        ),
    )
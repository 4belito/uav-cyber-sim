from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rid_localization.core.simulation import (
    SimulationResult,
)
from rid_localization.localization.result import (
    LocalizationResult,
)


@dataclass
class LocalizationMetrics:

    position_error_m: np.ndarray
    horizontal_error_m: np.ndarray
    vertical_error_m: np.ndarray

    rmse_3d_m: float
    rmse_horizontal_m: float
    rmse_vertical_m: float

    mean_error_m: float
    median_error_m: float
    p95_error_m: float
    max_error_m: float

    availability: float


def compute_localization_metrics(
    simulation_result: SimulationResult,
    localization_result: LocalizationResult,
) -> LocalizationMetrics:

    truth = (
        simulation_result
        .spoofer_positions
    )

    estimate = (
        localization_result
        .estimated_positions
    )

    valid = (
        localization_result.valid
        & np.all(
            np.isfinite(estimate),
            axis=1,
        )
    )

    error_vector = np.full_like(
        truth,
        np.nan,
        dtype=float,
    )

    error_vector[valid] = (
        estimate[valid]
        - truth[valid]
    )

    position_error = np.full(
        len(truth),
        np.nan,
    )

    horizontal_error = np.full(
        len(truth),
        np.nan,
    )

    vertical_error = np.full(
        len(truth),
        np.nan,
    )

    position_error[valid] = np.linalg.norm(
        error_vector[valid],
        axis=1,
    )

    horizontal_error[valid] = np.linalg.norm(
        error_vector[valid, :2],
        axis=1,
    )

    vertical_error[valid] = np.abs(
        error_vector[valid, 2]
    )

    availability = float(
        np.mean(valid)
    )

    if not np.any(valid):

        return LocalizationMetrics(
            position_error_m=position_error,
            horizontal_error_m=horizontal_error,
            vertical_error_m=vertical_error,
            rmse_3d_m=np.nan,
            rmse_horizontal_m=np.nan,
            rmse_vertical_m=np.nan,
            mean_error_m=np.nan,
            median_error_m=np.nan,
            p95_error_m=np.nan,
            max_error_m=np.nan,
            availability=availability,
        )

    def rmse(values):
        values = values[np.isfinite(values)]

        return float(
            np.sqrt(
                np.mean(values**2)
            )
        )

    valid_position_error = (
        position_error[valid]
    )

    return LocalizationMetrics(
        position_error_m=position_error,
        horizontal_error_m=horizontal_error,
        vertical_error_m=vertical_error,

        rmse_3d_m=rmse(
            position_error
        ),

        rmse_horizontal_m=rmse(
            horizontal_error
        ),

        rmse_vertical_m=rmse(
            vertical_error
        ),

        mean_error_m=float(
            np.mean(
                valid_position_error
            )
        ),

        median_error_m=float(
            np.median(
                valid_position_error
            )
        ),

        p95_error_m=float(
            np.percentile(
                valid_position_error,
                95,
            )
        ),

        max_error_m=float(
            np.max(
                valid_position_error
            )
        ),

        availability=availability,
    )
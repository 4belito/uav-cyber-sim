from __future__ import annotations

import numpy as np

from rid_localization.core.simulation import (
    SimulationResult,
)
from rid_localization.localization.multilateration import (
    RangeMultilateration,
)
from rid_localization.localization.result import (
    LocalizationResult,
)
from rid_localization.localization.rssi_range import (
    RSSIRangeEstimator,
)


class RSSILocalizer:
    """
    RSSI-only transmitter localizer.

    Pipeline:

        RSSI
          ->
        estimated range
          ->
        3-D multilateration
          ->
        estimated transmitter position
    """

    def __init__(
        self,
        range_estimator: RSSIRangeEstimator,
    ):
        self.range_estimator = (
            range_estimator
        )

        self.multilateration = (
            RangeMultilateration()
        )

    def localize(
        self,
        simulation_result: SimulationResult,
    ) -> LocalizationResult:

        observer_ids = list(
            simulation_result
            .observer_positions
            .keys()
        )

        n_samples = len(
            simulation_result.time
        )

        estimated_positions = np.full(
            (n_samples, 3),
            np.nan,
        )

        valid = np.zeros(
            n_samples,
            dtype=bool,
        )

        rank = np.zeros(
            n_samples,
            dtype=int,
        )

        condition_number = np.full(
            n_samples,
            np.inf,
        )

        estimated_ranges = {}

        # ------------------------------------------------------
        # Convert RSSI histories into range histories
        # ------------------------------------------------------

        for observer_id in observer_ids:

            estimated_ranges[
                observer_id
            ] = (
                self.range_estimator
                .estimate_ranges(
                    simulation_result
                    .rssi_dbm[
                        observer_id
                    ]
                )
            )

        # ------------------------------------------------------
        # Solve one multilateration problem per timestep
        # ------------------------------------------------------

        for k in range(n_samples):

            observer_positions = np.asarray([
                simulation_result
                .observer_positions[
                    observer_id
                ][k]
                for observer_id
                in observer_ids
            ])

            ranges_m = np.asarray([
                estimated_ranges[
                    observer_id
                ][k]
                for observer_id
                in observer_ids
            ])

            solution = (
                self.multilateration
                .estimate(
                    observer_positions=(
                        observer_positions
                    ),
                    ranges_m=ranges_m,
                )
            )

            estimated_positions[k] = (
                solution.position
            )

            valid[k] = (
                solution.valid
            )

            rank[k] = (
                solution.rank
            )

            condition_number[k] = (
                solution.condition_number
            )

        return LocalizationResult(
            time=simulation_result.time.copy(),
            estimated_positions=(
                estimated_positions
            ),
            valid=valid,
            rank=rank,
            condition_number=(
                condition_number
            ),
            estimated_ranges=(
                estimated_ranges
            ),
            method="RSSI",
        )
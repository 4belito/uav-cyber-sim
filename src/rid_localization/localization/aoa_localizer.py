from __future__ import annotations

import numpy as np

from rid_localization.localization.bearing import (
    BearingLineLocalizer,
)
from rid_localization.localization.result import (
    LocalizationResult,
)
from rid_localization.sensors.aoa_phase_estimator import (
    PhaseDirectionEstimator,
)
from rid_localization.utils.rotation import (
    body_to_world,
)


class AoALocalizer:
    """
    Phase-derived AoA localization.
    """

    def __init__(
        self,
        phase_estimator: PhaseDirectionEstimator,
    ):
        self.phase_estimator = (
            phase_estimator
        )

        self.bearing_localizer = (
            BearingLineLocalizer()
        )

    def localize(
        self,
        simulation_result,
        phase_measurements,
        observer_attitudes,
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

        # Reuse this field for now to carry no range data.
        empty_ranges = {}

        for k in range(
            n_samples
        ):

            positions = []
            directions_world = []

            for observer_id in observer_ids:

                phases = (
                    phase_measurements[
                        observer_id
                    ][k]
                )

                try:

                    direction_body = (
                        self.phase_estimator
                        .estimate_direction(
                            phases
                        )
                    )

                except ValueError:

                    # No valid bearing from this observer
                    # at this timestep.
                    continue

                roll, pitch, yaw = (
                    observer_attitudes[
                        observer_id
                    ][k]
                )

                direction_world = (
                    body_to_world(
                        direction_body,
                        roll=roll,
                        pitch=pitch,
                        yaw=yaw,
                    )
                )

                positions.append(
                    simulation_result
                    .observer_positions[
                        observer_id
                    ][k]
                )

                directions_world.append(
                    direction_world
                )
            # --------------------------------------------------
            # At least two valid bearings are required
            # for 3-D bearing-line localization.
            #
            # Under sufficiently large phase noise, individual
            # array measurements may be rejected because the
            # reconstructed direction is physically inconsistent.
            # If too few bearings remain, mark this timestep as
            # unavailable instead of calling the solver.
            # --------------------------------------------------

            if len(positions) < 2:

                estimated_positions[k] = np.full(
                    3,
                    np.nan,
                )

                valid[k] = False
                rank[k] = 0
                condition_number[k] = np.inf

                continue
            
            solution = (
                self.bearing_localizer
                .estimate(
                    observer_positions=np.asarray(
                        positions
                    ),
                    directions=np.asarray(
                        directions_world
                    ),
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
            estimated_positions=estimated_positions,
            valid=valid,
            rank=rank,
            condition_number=condition_number,
            estimated_ranges=empty_ranges,
            method="AoA",
        )
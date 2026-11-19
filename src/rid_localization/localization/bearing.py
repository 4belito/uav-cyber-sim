from __future__ import annotations

import numpy as np


class BearingSolution:

    def __init__(
        self,
        position,
        valid,
        rank,
        condition_number,
        residual_norm=np.nan,
    ):
        self.position = np.asarray(
            position,
            dtype=float,
        )

        self.valid = bool(valid)
        self.rank = int(rank)

        self.condition_number = float(
            condition_number
        )

        self.residual_norm = float(
            residual_norm
        )


class BearingLineLocalizer:
    """
    Least-squares intersection of 3-D bearing lines.

    Observer i supplies:

        position p_i
        unit bearing u_i

    The estimate minimizes perpendicular distance from the
    candidate transmitter position to all bearing lines.
    """

    def estimate(
        self,
        observer_positions: np.ndarray,
        directions: np.ndarray,
    ) -> BearingSolution:

        positions = np.asarray(
            observer_positions,
            dtype=float,
        )

        directions = np.asarray(
            directions,
            dtype=float,
        )
        # Gracefully handle no available bearings.
        if positions.size == 0:

            return BearingSolution(
                position=np.full(3, np.nan),
                valid=False,
                rank=0,
                condition_number=np.inf,
            )
        
        if positions.ndim != 2:
            raise ValueError(
                "observer_positions must be 2-D."
            )

        if positions.shape[1] != 3:
            raise ValueError(
                "Observer positions must be 3-D."
            )

        if directions.shape != positions.shape:
            raise ValueError(
                "directions must have the same shape "
                "as observer_positions."
            )

        valid_mask = (
            np.all(
                np.isfinite(positions),
                axis=1,
            )
            & np.all(
                np.isfinite(directions),
                axis=1,
            )
        )

        positions = positions[
            valid_mask
        ]

        directions = directions[
            valid_mask
        ]

        if len(positions) < 2:

            return BearingSolution(
                position=np.full(3, np.nan),
                valid=False,
                rank=0,
                condition_number=np.inf,
            )

        # Normalize directions.
        norms = np.linalg.norm(
            directions,
            axis=1,
        )

        good = norms > 0.0

        positions = positions[good]
        directions = directions[good]
        norms = norms[good]

        if len(positions) < 2:

            return BearingSolution(
                position=np.full(3, np.nan),
                valid=False,
                rank=0,
                condition_number=np.inf,
            )

        directions = (
            directions
            / norms[:, None]
        )

        # ------------------------------------------------------
        # Build:
        #
        # A = sum(I - uu^T)
        #
        # b = sum((I - uu^T)p_i)
        # ------------------------------------------------------

        A = np.zeros(
            (3, 3),
            dtype=float,
        )

        b = np.zeros(
            3,
            dtype=float,
        )

        identity = np.eye(3)

        for position, direction in zip(
            positions,
            directions,
        ):

            projection = (
                identity
                - np.outer(
                    direction,
                    direction,
                )
            )

            A += projection

            b += (
                projection
                @ position
            )

        rank = int(
            np.linalg.matrix_rank(A)
        )

        if rank < 3:

            return BearingSolution(
                position=np.full(3, np.nan),
                valid=False,
                rank=rank,
                condition_number=np.inf,
            )

        condition_number = float(
            np.linalg.cond(A)
        )

        position = np.linalg.solve(
            A,
            b,
        )

        # Perpendicular line-distance residuals.
        residuals = []

        for observer_position, direction in zip(
            positions,
            directions,
        ):

            displacement = (
                position
                - observer_position
            )

            perpendicular = (
                displacement
                - np.dot(
                    displacement,
                    direction,
                )
                * direction
            )

            residuals.append(
                np.linalg.norm(
                    perpendicular
                )
            )

        residual_norm = float(
            np.linalg.norm(
                residuals
            )
        )

        return BearingSolution(
            position=position,
            valid=True,
            rank=rank,
            condition_number=condition_number,
            residual_norm=residual_norm,
        )
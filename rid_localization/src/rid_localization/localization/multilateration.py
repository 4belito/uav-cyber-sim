from __future__ import annotations

import numpy as np


class MultilaterationResult:
    """
    Result of one instantaneous multilateration solution.
    """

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


class RangeMultilateration:
    """
    Linearized 3-D range multilateration.

    For observer positions p_i and measured ranges r_i:

        ||x - p_i||^2 = r_i^2

    Subtracting the reference-observer equation from
    each remaining equation eliminates ||x||^2 and
    produces:

        A x = b

    The system requires rank(A) = 3 for an unconstrained
    unique 3-D solution.
    """

    def estimate(
        self,
        observer_positions: np.ndarray,
        ranges_m: np.ndarray,
    ) -> MultilaterationResult:

        observer_positions = np.asarray(
            observer_positions,
            dtype=float,
        )

        ranges_m = np.asarray(
            ranges_m,
            dtype=float,
        )

        if observer_positions.ndim != 2:
            raise ValueError(
                "observer_positions must be a 2-D array."
            )

        if observer_positions.shape[1] != 3:
            raise ValueError(
                "Observer positions must be 3-D."
            )

        if len(observer_positions) != len(ranges_m):
            raise ValueError(
                "Number of observer positions and ranges "
                "must match."
            )

        # ------------------------------------------------------
        # Remove invalid measurements
        # ------------------------------------------------------

        valid_mask = (
            np.all(
                np.isfinite(observer_positions),
                axis=1,
            )
            & np.isfinite(ranges_m)
            & (ranges_m > 0.0)
        )

        positions = observer_positions[
            valid_mask
        ]

        ranges = ranges_m[
            valid_mask
        ]

        # At least four ranges are required for the
        # unconstrained linearized 3-D formulation.
        if len(positions) < 4:

            return MultilaterationResult(
                position=np.full(3, np.nan),
                valid=False,
                rank=max(
                    0,
                    len(positions) - 1,
                ),
                condition_number=np.inf,
            )

        # ------------------------------------------------------
        # Choose observer 0 as reference
        # ------------------------------------------------------

        p0 = positions[0]
        r0 = ranges[0]

        A_rows = []
        b_rows = []

        for pi, ri in zip(
            positions[1:],
            ranges[1:],
        ):

            # From:
            #
            # ||x-p_i||^2 - ||x-p_0||^2
            #     = r_i^2 - r_0^2
            #
            # obtain:
            #
            # 2(p_i-p_0)^T x
            #     =
            # ||p_i||^2 - ||p_0||^2
            # + r_0^2 - r_i^2

            A_rows.append(
                2.0 * (pi - p0)
            )

            b_rows.append(
                np.dot(pi, pi)
                - np.dot(p0, p0)
                + r0**2
                - ri**2
            )

        A = np.asarray(
            A_rows,
            dtype=float,
        )

        b = np.asarray(
            b_rows,
            dtype=float,
        )

        rank = int(
            np.linalg.matrix_rank(A)
        )

        if rank < 3:

            return MultilaterationResult(
                position=np.full(3, np.nan),
                valid=False,
                rank=rank,
                condition_number=np.inf,
            )

        condition_number = float(
            np.linalg.cond(A)
        )

        # Works for exactly determined and overdetermined
        # systems.
        position, _, _, _ = (
            np.linalg.lstsq(
                A,
                b,
                rcond=None,
            )
        )

        residuals = (
            np.linalg.norm(
                positions - position,
                axis=1,
            )
            - ranges
        )

        residual_norm = float(
            np.linalg.norm(residuals)
        )

        return MultilaterationResult(
            position=position,
            valid=True,
            rank=rank,
            condition_number=condition_number,
            residual_norm=residual_norm,
        )
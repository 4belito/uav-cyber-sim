from __future__ import annotations

from dataclasses import dataclass

import numpy as np


SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass
class DopplerBatchResult:

    state: np.ndarray
    valid: bool

    residual_rmse_hz: float

    iterations: int

    condition_number: float


class DopplerBatchLocalizer:
    """
    Batch constant-velocity Doppler-only estimator.

    State:

        x = [x0, y0, z0, vx, vy, vz]

    where p0 is transmitter position at reference time t=0.

    Uses damped Gauss-Newton / Levenberg-Marquardt style
    iterations with numerical Jacobian.
    """

    def __init__(
        self,
        carrier_frequency_hz: float,
        max_iterations: int = 50,
        damping: float = 1e-3,
        tolerance: float = 1e-7,
    ):
        self.frequency_hz = float(
            carrier_frequency_hz
        )

        self.wavelength_m = (
            SPEED_OF_LIGHT_MPS
            / self.frequency_hz
        )

        self.max_iterations = int(
            max_iterations
        )

        self.damping = float(
            damping
        )

        self.tolerance = float(
            tolerance
        )

    def predict_measurements(
        self,
        state: np.ndarray,
        times: np.ndarray,
        observer_positions: np.ndarray,
        observer_velocities: np.ndarray,
    ) -> np.ndarray:

        state = np.asarray(
            state,
            dtype=float,
        )

        p0 = state[:3]
        velocity = state[3:]

        predictions = []

        for (
            t,
            observer_position,
            observer_velocity,
        ) in zip(
            times,
            observer_positions,
            observer_velocities,
        ):

            tx_position = (
                p0
                + velocity * t
            )

            displacement = (
                tx_position
                - observer_position
            )

            distance = np.linalg.norm(
                displacement
            )

            if distance <= 1e-9:

                predictions.append(
                    np.nan
                )

                continue

            los = (
                displacement
                / distance
            )

            relative_velocity = (
                velocity
                - observer_velocity
            )

            range_rate = np.dot(
                relative_velocity,
                los,
            )

            doppler = (
                -range_rate
                / self.wavelength_m
            )

            predictions.append(
                doppler
            )

        return np.asarray(
            predictions,
            dtype=float,
        )

    def numerical_jacobian(
        self,
        state,
        times,
        observer_positions,
        observer_velocities,
    ):

        base = self.predict_measurements(
            state,
            times,
            observer_positions,
            observer_velocities,
        )

        J = np.zeros(
            (
                len(base),
                len(state),
            )
        )

        # Position and velocity perturbations use
        # different scales.
        steps = np.array([
            1e-3,
            1e-3,
            1e-3,
            1e-5,
            1e-5,
            1e-5,
        ])

        for j in range(
            len(state)
        ):

            perturbed = (
                state.copy()
            )

            perturbed[j] += (
                steps[j]
            )

            shifted = (
                self.predict_measurements(
                    perturbed,
                    times,
                    observer_positions,
                    observer_velocities,
                )
            )

            J[:, j] = (
                shifted - base
            ) / steps[j]

        return J

    def estimate(
        self,
        times: np.ndarray,
        observer_positions: np.ndarray,
        observer_velocities: np.ndarray,
        doppler_hz: np.ndarray,
        initial_state: np.ndarray,
    ) -> DopplerBatchResult:

        times = np.asarray(
            times,
            dtype=float,
        )

        positions = np.asarray(
            observer_positions,
            dtype=float,
        )

        velocities = np.asarray(
            observer_velocities,
            dtype=float,
        )

        measurements = np.asarray(
            doppler_hz,
            dtype=float,
        )

        valid_mask = (
            np.isfinite(times)
            & np.all(
                np.isfinite(
                    positions
                ),
                axis=1,
            )
            & np.all(
                np.isfinite(
                    velocities
                ),
                axis=1,
            )
            & np.isfinite(
                measurements
            )
        )

        times = times[
            valid_mask
        ]

        positions = positions[
            valid_mask
        ]

        velocities = velocities[
            valid_mask
        ]

        measurements = measurements[
            valid_mask
        ]

        if len(measurements) < 6:

            return DopplerBatchResult(
                state=np.full(
                    6,
                    np.nan,
                ),
                valid=False,
                residual_rmse_hz=np.nan,
                iterations=0,
                condition_number=np.inf,
            )

        state = np.asarray(
            initial_state,
            dtype=float,
        ).copy()

        damping = (
            self.damping
        )

        previous_cost = np.inf

        final_condition = np.inf

        for iteration in range(
            self.max_iterations
        ):

            predicted = (
                self.predict_measurements(
                    state,
                    times,
                    positions,
                    velocities,
                )
            )

            residual = (
                measurements
                - predicted
            )

            J = self.numerical_jacobian(
                state,
                times,
                positions,
                velocities,
            )

            normal = (
                J.T @ J
            )

            final_condition = float(
                np.linalg.cond(
                    normal
                )
            )

            lhs = (
                normal
                + damping
                * np.eye(6)
            )

            rhs = (
                J.T @ residual
            )

            try:

                delta = np.linalg.solve(
                    lhs,
                    rhs,
                )

            except np.linalg.LinAlgError:

                return DopplerBatchResult(
                    state=np.full(
                        6,
                        np.nan,
                    ),
                    valid=False,
                    residual_rmse_hz=np.nan,
                    iterations=iteration,
                    condition_number=np.inf,
                )

            candidate = (
                state + delta
            )

            candidate_prediction = (
                self.predict_measurements(
                    candidate,
                    times,
                    positions,
                    velocities,
                )
            )

            candidate_residual = (
                measurements
                - candidate_prediction
            )

            cost = float(
                np.mean(
                    candidate_residual**2
                )
            )

            if cost < previous_cost:

                state = candidate

                if (
                    np.linalg.norm(
                        delta
                    )
                    < self.tolerance
                ):
                    break

                previous_cost = cost

                damping = max(
                    damping / 2.0,
                    1e-12,
                )

            else:

                damping *= 10.0

        final_prediction = (
            self.predict_measurements(
                state,
                times,
                positions,
                velocities,
            )
        )

        final_residual = (
            measurements
            - final_prediction
        )

        residual_rmse = float(
            np.sqrt(
                np.mean(
                    final_residual**2
                )
            )
        )

        valid = (
            np.all(
                np.isfinite(
                    state
                )
            )
        )

        return DopplerBatchResult(
            state=state,
            valid=valid,
            residual_rmse_hz=(
                residual_rmse
            ),
            iterations=(
                iteration + 1
            ),
            condition_number=(
                final_condition
            ),
        )
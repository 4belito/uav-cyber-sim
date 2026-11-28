from __future__ import annotations

import numpy as np

from rid_localization.planning.doppler_information import (
    doppler_state_jacobian,
)
from rid_localization.planning.point_mass import (
    PointMassModel,
    PointMassState,
)
from rid_localization.planning.trajectory_parameterization import (
    rollout_multi_uav,
    unpack_accelerations,
)


def state_scaling_matrix(
    position_scale_m: float,
    velocity_scale_mps: float,
) -> np.ndarray:
    """
    Scaling matrix for

        x = S x_scaled

    where the target state is

        [position, velocity].

    Typical scales might be:

        position_scale_m = 100
        velocity_scale_mps = 10
    """

    return np.diag([
        position_scale_m,
        position_scale_m,
        position_scale_m,
        velocity_scale_mps,
        velocity_scale_mps,
        velocity_scale_mps,
    ])


def scaled_jacobian(
    H: np.ndarray,
    scaling_matrix: np.ndarray,
) -> np.ndarray:
    """
    If

        x = S x_scaled,

    then

        dh/dx_scaled = H S.
    """

    return (
        H
        @ scaling_matrix
    )


def d_optimal_running_objective(
    decision_vector: np.ndarray,
    *,
    model: PointMassModel,
    initial_states: list[PointMassState],
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    carrier_frequency_hz: float,
    noise_std_hz: float,
    num_steps: int,
    dt: float,
    position_scale_m: float,
    velocity_scale_mps: float,
    regularization: float = 1e-6,
) -> float:
    """
    Negative running D-optimal objective.

    SciPy minimizes functions, so this returns

        - sum_k log det(J_k + eps I) * dt

    The optimizer therefore maximizes accumulated
    information throughout the planning horizon.
    """

    num_uavs = len(
        initial_states
    )

    accelerations = (
        unpack_accelerations(
            decision_vector=decision_vector,
            num_uavs=num_uavs,
            num_steps=num_steps,
        )
    )

    (
        positions,
        velocities,
    ) = rollout_multi_uav(
        model=model,
        initial_states=initial_states,
        accelerations=accelerations,
        dt=dt,
    )

    S = state_scaling_matrix(
        position_scale_m=position_scale_m,
        velocity_scale_mps=velocity_scale_mps,
    )

    J = np.zeros(
        (
            6,
            6,
        )
    )

    objective = 0.0

    # ----------------------------------------------------------
    # Measurements occur after each propagated control interval.
    # ----------------------------------------------------------

    for k in range(
        1,
        num_steps + 1,
    ):

        elapsed_time = (
            k * dt
        )

        for i in range(
            num_uavs
        ):

            H = doppler_state_jacobian(
                initial_target_position=(
                    target_position
                ),
                target_velocity=(
                    target_velocity
                ),
                observer_position=(
                    positions[
                        i,
                        k,
                    ]
                ),
                observer_velocity=(
                    velocities[
                        i,
                        k,
                    ]
                ),
                elapsed_time_s=(
                    elapsed_time
                ),
                carrier_frequency_hz=(
                    carrier_frequency_hz
                ),
            )

            H_scaled = (
                scaled_jacobian(
                    H,
                    S,
                )
            )

            J += (
                H_scaled.T
                @ H_scaled
                / noise_std_hz**2
            )

        regularized = (
            J
            + regularization
            * np.eye(6)
        )

        sign, logdet = (
            np.linalg.slogdet(
                regularized
            )
        )

        if sign <= 0:
            return 1e12

        objective += (
            logdet
            * dt
        )

    # SciPy minimizes.
    return -float(
        objective
    )
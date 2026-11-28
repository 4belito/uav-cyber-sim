from __future__ import annotations

import numpy as np

from rid_localization.planning.point_mass import (
    PointMassModel,
    PointMassState,
    rollout_point_mass,
)


def unpack_accelerations(
    decision_vector: np.ndarray,
    num_uavs: int,
    num_steps: int,
) -> np.ndarray:
    """
    Convert the optimizer decision vector into

        accelerations[uav, step, xyz]

    Shape:
        (num_uavs, num_steps, 3)
    """

    decision_vector = np.asarray(
        decision_vector,
        dtype=float,
    )

    expected_size = (
        num_uavs
        * num_steps
        * 3
    )

    if decision_vector.size != expected_size:
        raise ValueError(
            f"Expected {expected_size} decision variables, "
            f"got {decision_vector.size}."
        )

    return decision_vector.reshape(
        num_uavs,
        num_steps,
        3,
    )


def rollout_multi_uav(
    model: PointMassModel,
    initial_states: list[PointMassState],
    accelerations: np.ndarray,
    dt: float,
):
    """
    Roll out all observer UAVs.

    Parameters
    ----------
    accelerations:
        Shape (N, K, 3).

    Returns
    -------
    positions:
        Shape (N, K+1, 3).

    velocities:
        Shape (N, K+1, 3).
    """

    accelerations = np.asarray(
        accelerations,
        dtype=float,
    )

    num_uavs = len(
        initial_states
    )

    if accelerations.ndim != 3:
        raise ValueError(
            "accelerations must have shape (N, K, 3)."
        )

    if accelerations.shape[0] != num_uavs:
        raise ValueError(
            "Number of acceleration sequences "
            "must match number of UAVs."
        )

    if accelerations.shape[2] != 3:
        raise ValueError(
            "Final acceleration dimension must be 3."
        )

    num_steps = (
        accelerations.shape[1]
    )

    positions = np.zeros(
        (
            num_uavs,
            num_steps + 1,
            3,
        )
    )

    velocities = np.zeros_like(
        positions
    )

    for i in range(
        num_uavs
    ):

        (
            positions[i],
            velocities[i],
        ) = rollout_point_mass(
            model=model,
            initial_state=initial_states[i],
            accelerations=accelerations[i],
            dt=dt,
        )

    return (
        positions,
        velocities,
    )
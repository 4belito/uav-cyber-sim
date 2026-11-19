from __future__ import annotations

import numpy as np


def target_acceleration(
    time_s: float,
) -> np.ndarray:
    """
    Mildly maneuvering physical target.

    The observer planner does NOT know this future
    acceleration schedule.
    """

    t = float(
        time_s
    )

    if t < 20.0:

        return np.array([
            0.0,
            0.0,
            0.0,
        ])

    if t < 35.0:

        # Gradual horizontal turn.
        return np.array([
            -0.10,
            0.18,
            0.0,
        ])

    if t < 45.0:

        # Mild climb.
        return np.array([
            0.0,
            0.0,
            0.08,
        ])

    return np.array([
        0.08,
        -0.12,
        -0.03,
    ])


def propagate_target(
    position: np.ndarray,
    velocity: np.ndarray,
    acceleration: np.ndarray,
    dt: float,
):

    next_position = (
        position
        + velocity * dt
        + 0.5
        * acceleration
        * dt**2
    )

    next_velocity = (
        velocity
        + acceleration
        * dt
    )

    return (
        next_position,
        next_velocity,
    )


def propagate_observers(
    positions: np.ndarray,
    velocities: np.ndarray,
    accelerations: np.ndarray,
    dt: float,
    max_speed: float,
):

    next_positions = (
        positions
        + velocities * dt
        + 0.5
        * accelerations
        * dt**2
    )

    next_velocities = (
        velocities
        + accelerations
        * dt
    )

    for i in range(
        len(
            next_velocities
        )
    ):

        speed = np.linalg.norm(
            next_velocities[i]
        )

        if speed > max_speed:

            next_velocities[i] *= (
                max_speed
                / speed
            )

    return (
        next_positions,
        next_velocities,
    )
from __future__ import annotations

import numpy as np


def clip_acceleration(
    acceleration: np.ndarray,
    max_acceleration: float,
) -> np.ndarray:

    acceleration = np.asarray(
        acceleration,
        dtype=float,
    )

    magnitude = np.linalg.norm(
        acceleration
    )

    if magnitude <= max_acceleration:
        return acceleration

    return (
        acceleration
        * max_acceleration
        / magnitude
    )


def constant_velocity_control(
    positions: np.ndarray,
    velocities: np.ndarray,
    **kwargs,
) -> np.ndarray:
    """
    No acceleration.
    """

    return np.zeros_like(
        velocities
    )


def circular_control(
    positions: np.ndarray,
    velocities: np.ndarray,
    target_position: np.ndarray,
    max_acceleration: float,
    desired_radius: float = 180.0,
    radial_gain: float = 0.015,
    tangential_gain: float = 0.12,
) -> np.ndarray:
    """
    Hand-designed surveillance controller.

    Encourages each UAV to orbit the estimated target while
    maintaining approximately desired_radius.
    """

    num_uavs = positions.shape[0]

    accelerations = np.zeros_like(
        positions
    )

    for i in range(num_uavs):

        relative = (
            positions[i]
            - target_position
        )

        horizontal = relative.copy()
        horizontal[2] = 0.0

        radius = np.linalg.norm(
            horizontal
        )

        if radius < 1e-9:
            continue

        radial_hat = (
            horizontal
            / radius
        )

        tangent_hat = np.array([
            -radial_hat[1],
            radial_hat[0],
            0.0,
        ])

        radial_error = (
            radius
            - desired_radius
        )

        acceleration = (
            -radial_gain
            * radial_error
            * radial_hat
            +
            tangential_gain
            * tangent_hat
        )

        accelerations[i] = (
            clip_acceleration(
                acceleration,
                max_acceleration,
            )
        )

    return accelerations


def geometry_control(
    positions: np.ndarray,
    velocities: np.ndarray,
    target_position: np.ndarray,
    max_acceleration: float,
    desired_radius: float = 180.0,
    radial_gain: float = 0.02,
    angular_gain: float = 0.03,
) -> np.ndarray:
    """
    Simple non-FIM geometry heuristic.

    Desired azimuths are separated by 120 degrees.
    This provides a stronger comparison than constant velocity.
    """

    num_uavs = positions.shape[0]

    if num_uavs != 3:
        raise ValueError(
            "geometry_control currently expects 3 UAVs."
        )

    accelerations = np.zeros_like(
        positions
    )

    desired_angles = np.array([
        0.0,
        2.0 * np.pi / 3.0,
        4.0 * np.pi / 3.0,
    ])

    for i in range(num_uavs):

        desired_position = (
            target_position
            +
            np.array([
                desired_radius
                * np.cos(
                    desired_angles[i]
                ),
                desired_radius
                * np.sin(
                    desired_angles[i]
                ),
                positions[i, 2]
                - target_position[2],
            ])
        )

        error = (
            desired_position
            - positions[i]
        )

        acceleration = (
            radial_gain
            * error
            -
            angular_gain
            * velocities[i]
        )

        accelerations[i] = (
            clip_acceleration(
                acceleration,
                max_acceleration,
            )
        )

    return accelerations
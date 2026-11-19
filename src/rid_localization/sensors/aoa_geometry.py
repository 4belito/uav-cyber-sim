from __future__ import annotations

import numpy as np


def direction_from_positions(
    transmitter_position,
    receiver_position,
) -> np.ndarray:
    """
    Unit vector pointing from receiver to transmitter.
    """

    transmitter_position = np.asarray(
        transmitter_position,
        dtype=float,
    )

    receiver_position = np.asarray(
        receiver_position,
        dtype=float,
    )

    displacement = (
        transmitter_position
        - receiver_position
    )

    distance = np.linalg.norm(
        displacement
    )

    if distance <= 0:
        raise ValueError(
            "Transmitter and receiver positions "
            "cannot be identical."
        )

    return (
        displacement
        / distance
    )


def direction_to_azimuth_elevation(
    direction,
) -> tuple[float, float]:
    """
    Convert direction vector into azimuth/elevation.

    Returns radians.

    Azimuth:
        atan2(y, x)

    Elevation:
        atan2(z, horizontal_range)
    """

    direction = np.asarray(
        direction,
        dtype=float,
    )

    direction = (
        direction
        / np.linalg.norm(direction)
    )

    x, y, z = direction

    azimuth = np.arctan2(
        y,
        x,
    )

    horizontal = np.hypot(
        x,
        y,
    )

    elevation = np.arctan2(
        z,
        horizontal,
    )

    return (
        float(azimuth),
        float(elevation),
    )


def azimuth_elevation_to_direction(
    azimuth: float,
    elevation: float,
) -> np.ndarray:
    """
    Convert azimuth/elevation into unit direction.
    """

    ce = np.cos(elevation)

    return np.array([
        ce * np.cos(azimuth),
        ce * np.sin(azimuth),
        np.sin(elevation),
    ])
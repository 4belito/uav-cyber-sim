from __future__ import annotations

import numpy as np


def rotation_matrix_body_to_world(
    roll: float,
    pitch: float,
    yaw: float,
) -> np.ndarray:
    """
    Body-to-world rotation using:

        R = Rz(yaw) Ry(pitch) Rx(roll)

    Angles are in radians.
    """

    cr = np.cos(roll)
    sr = np.sin(roll)

    cp = np.cos(pitch)
    sp = np.sin(pitch)

    cy = np.cos(yaw)
    sy = np.sin(yaw)

    rx = np.array([
        [1.0, 0.0, 0.0],
        [0.0, cr, -sr],
        [0.0, sr, cr],
    ])

    ry = np.array([
        [cp, 0.0, sp],
        [0.0, 1.0, 0.0],
        [-sp, 0.0, cp],
    ])

    rz = np.array([
        [cy, -sy, 0.0],
        [sy, cy, 0.0],
        [0.0, 0.0, 1.0],
    ])

    return (
        rz @ ry @ rx
    )


def world_to_body(
    vector_world: np.ndarray,
    roll: float,
    pitch: float,
    yaw: float,
) -> np.ndarray:

    rotation = (
        rotation_matrix_body_to_world(
            roll=roll,
            pitch=pitch,
            yaw=yaw,
        )
    )

    return (
        rotation.T
        @ np.asarray(
            vector_world,
            dtype=float,
        )
    )


def body_to_world(
    vector_body: np.ndarray,
    roll: float,
    pitch: float,
    yaw: float,
) -> np.ndarray:

    rotation = (
        rotation_matrix_body_to_world(
            roll=roll,
            pitch=pitch,
            yaw=yaw,
        )
    )

    return (
        rotation
        @ np.asarray(
            vector_body,
            dtype=float,
        )
    )
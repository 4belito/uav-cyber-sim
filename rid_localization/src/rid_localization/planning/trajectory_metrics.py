from __future__ import annotations

import numpy as np

from rid_localization.planning.doppler_information import (
    doppler_state_jacobian,
)


def update_fim(
    J: np.ndarray,
    *,
    target_p0: np.ndarray,
    target_velocity: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    elapsed_time_s: float,
    carrier_frequency_hz: float,
    noise_std_hz: float,
    position_scale_m: float,
    velocity_scale_mps: float,
) -> np.ndarray:

    S = np.diag([
        position_scale_m,
        position_scale_m,
        position_scale_m,
        velocity_scale_mps,
        velocity_scale_mps,
        velocity_scale_mps,
    ])

    updated = J.copy()

    for i in range(
        observer_positions.shape[0]
    ):

        H = doppler_state_jacobian(
            initial_target_position=(
                target_p0
            ),
            target_velocity=(
                target_velocity
            ),
            observer_position=(
                observer_positions[i]
            ),
            observer_velocity=(
                observer_velocities[i]
            ),
            elapsed_time_s=(
                elapsed_time_s
            ),
            carrier_frequency_hz=(
                carrier_frequency_hz
            ),
        )

        Hs = H @ S

        updated += (
            Hs.T
            @ Hs
            / noise_std_hz**2
        )

    return updated


def fim_metrics(
    J: np.ndarray,
):

    eigenvalues = np.linalg.eigvalsh(
        J
    )

    sign, logdet = np.linalg.slogdet(
        J
    )

    return {
        "logdet":
            float(logdet)
            if sign > 0
            else np.nan,

        "lambda_min":
            float(
                eigenvalues[0]
            ),

        "lambda_max":
            float(
                eigenvalues[-1]
            ),

        "trace":
            float(
                np.trace(J)
            ),
    }
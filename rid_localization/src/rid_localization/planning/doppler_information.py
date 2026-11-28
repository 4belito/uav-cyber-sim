from __future__ import annotations

from dataclasses import dataclass

import numpy as np


SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass
class DopplerGeometry:
    """
    Relative geometry between one observer and the target.
    """

    relative_position: np.ndarray
    range_m: float
    los_unit: np.ndarray
    relative_velocity: np.ndarray
    transverse_projector: np.ndarray


def wavelength_from_frequency(
    carrier_frequency_hz: float,
) -> float:

    carrier_frequency_hz = float(
        carrier_frequency_hz
    )

    if carrier_frequency_hz <= 0.0:
        raise ValueError(
            "carrier_frequency_hz must be positive."
        )

    return (
        SPEED_OF_LIGHT_MPS
        / carrier_frequency_hz
    )


def compute_geometry(
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
) -> DopplerGeometry:
    """
    Compute relative geometry for one observer.
    """

    target_position = np.asarray(
        target_position,
        dtype=float,
    )

    target_velocity = np.asarray(
        target_velocity,
        dtype=float,
    )

    observer_position = np.asarray(
        observer_position,
        dtype=float,
    )

    observer_velocity = np.asarray(
        observer_velocity,
        dtype=float,
    )

    relative_position = (
        target_position
        - observer_position
    )

    range_m = float(
        np.linalg.norm(
            relative_position
        )
    )

    if range_m <= 1e-12:
        raise ValueError(
            "Observer and target positions coincide."
        )

    los_unit = (
        relative_position
        / range_m
    )

    relative_velocity = (
        target_velocity
        - observer_velocity
    )

    transverse_projector = (
        np.eye(3)
        - np.outer(
            los_unit,
            los_unit,
        )
    )

    return DopplerGeometry(
        relative_position=relative_position,
        range_m=range_m,
        los_unit=los_unit,
        relative_velocity=relative_velocity,
        transverse_projector=(
            transverse_projector
        ),
    )


def predict_doppler_hz(
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
    carrier_frequency_hz: float,
) -> float:
    """
    Predict one-way Doppler shift.

    Sign convention:

        f_D = -(1/lambda) q^T u

    where

        q = v_target - v_observer
        u = LOS from observer to target
    """

    geometry = compute_geometry(
        target_position=target_position,
        target_velocity=target_velocity,
        observer_position=observer_position,
        observer_velocity=observer_velocity,
    )

    wavelength = wavelength_from_frequency(
        carrier_frequency_hz
    )

    return float(
        -(
            geometry.relative_velocity
            @ geometry.los_unit
        )
        / wavelength
    )


def doppler_state_jacobian(
    initial_target_position: np.ndarray,
    target_velocity: np.ndarray,
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
    elapsed_time_s: float,
    carrier_frequency_hz: float,
) -> np.ndarray:
    """
    Analytic Doppler Jacobian with respect to

        x = [p0_x, p0_y, p0_z,
             v_x,  v_y,  v_z]

    assuming

        p_target(t) = p0 + v_target * t

    Returns
    -------
    H:
        Shape (1, 6).
    """

    p0 = np.asarray(
        initial_target_position,
        dtype=float,
    )

    velocity = np.asarray(
        target_velocity,
        dtype=float,
    )

    t = float(
        elapsed_time_s
    )

    target_position = (
        p0
        + velocity * t
    )

    geometry = compute_geometry(
        target_position=target_position,
        target_velocity=velocity,
        observer_position=observer_position,
        observer_velocity=observer_velocity,
    )

    wavelength = wavelength_from_frequency(
        carrier_frequency_hz
    )

    q = geometry.relative_velocity
    u = geometry.los_unit
    P = geometry.transverse_projector
    rho = geometry.range_m

    # ----------------------------------------------------------
    # Position sensitivity
    #
    # dh/dp0 =
    # -(1/lambda*rho) q^T P
    # ----------------------------------------------------------

    dh_dp0 = (
        -1.0
        / (
            wavelength
            * rho
        )
        * (
            q @ P
        )
    )

    # ----------------------------------------------------------
    # Velocity sensitivity
    #
    # Velocity affects Doppler directly through q,
    # and indirectly because it changes target position.
    #
    # dh/dv =
    # -(1/lambda)
    # [u^T + (t/rho) q^T P]
    # ----------------------------------------------------------

    dh_dv = (
        -1.0
        / wavelength
        * (
            u
            + (
                t
                / rho
            )
            * (
                q @ P
            )
        )
    )

    H = np.concatenate([
        dh_dp0,
        dh_dv,
    ])

    return H.reshape(
        1,
        6,
    )


def measurement_information(
    H: np.ndarray,
    noise_std_hz: float,
) -> np.ndarray:
    """
    Fisher information contribution of one
    independent scalar Doppler measurement.
    """

    H = np.asarray(
        H,
        dtype=float,
    )

    sigma = float(
        noise_std_hz
    )

    if H.shape != (1, 6):
        raise ValueError(
            "H must have shape (1, 6)."
        )

    if sigma <= 0.0:
        raise ValueError(
            "noise_std_hz must be positive."
        )

    return (
        H.T
        @ H
        / sigma**2
    )


def accumulate_information(
    jacobians: list[np.ndarray],
    noise_std_hz: float,
    prior_information: np.ndarray | None = None,
) -> np.ndarray:
    """
    Sum Fisher information from multiple
    independent Doppler measurements.
    """

    if prior_information is None:

        J = np.zeros(
            (
                6,
                6,
            ),
            dtype=float,
        )

    else:

        J = np.asarray(
            prior_information,
            dtype=float,
        ).copy()

        if J.shape != (6, 6):
            raise ValueError(
                "prior_information must have shape (6, 6)."
            )

    for H in jacobians:

        J += measurement_information(
            H=H,
            noise_std_hz=noise_std_hz,
        )

    return J


def fim_metrics(
    J: np.ndarray,
    regularization: float = 1e-9,
) -> dict:
    """
    Useful diagnostics for trajectory planning.
    """

    J = np.asarray(
        J,
        dtype=float,
    )

    if J.shape != (6, 6):
        raise ValueError(
            "J must have shape (6, 6)."
        )

    # Symmetrize against tiny numerical error.
    J = 0.5 * (
        J + J.T
    )

    eigenvalues = np.linalg.eigvalsh(
        J
    )

    rank = int(
        np.linalg.matrix_rank(
            J
        )
    )

    positive = eigenvalues[
        eigenvalues > 1e-12
    ]

    if len(positive) >= 2:

        condition_number = float(
            positive[-1]
            / positive[0]
        )

    elif len(positive) == 1:

        condition_number = np.inf

    else:

        condition_number = np.inf

    regularized = (
        J
        + regularization
        * np.eye(6)
    )

    sign, logdet = np.linalg.slogdet(
        regularized
    )

    if sign <= 0:

        logdet = -np.inf

    return {
        "rank":
            rank,

        "eigenvalues":
            eigenvalues,

        "condition_number":
            condition_number,

        "logdet":
            float(
                logdet
            ),
    }
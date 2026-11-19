from __future__ import annotations

from dataclasses import dataclass

import numpy as np


C_LIGHT_MPS = 299_792_458.0


@dataclass
class UKFParameters:

    carrier_frequency_hz: float = 2.437e9

    doppler_noise_std_hz: float = 1.0

    process_accel_std_mps2: float = 1.5

    initial_position_std_m: float = 300.0

    initial_velocity_std_mps: float = 10.0

    alpha: float = 0.3

    beta: float = 2.0

    kappa: float = 0.0

    enable_nis_gate: bool = True

    nis_gate: float = 16.27

    covariance_eps: float = 1.0e-9

    range_eps_m: float = 1.0e-6


@dataclass
class UKFState:

    mean: np.ndarray

    covariance: np.ndarray


@dataclass
class UKFUpdateResult:

    state: UKFState

    predicted_mean: np.ndarray

    predicted_covariance: np.ndarray

    predicted_measurement: np.ndarray

    innovation: np.ndarray

    innovation_covariance: np.ndarray

    nis: float

    accepted: bool

    innovation_rmse_hz: float


def state_transition_matrix(
    dt: float,
):

    F = np.eye(
        6,
        dtype=float,
    )

    F[
        :3,
        3:
    ] = (
        dt
        * np.eye(3)
    )

    return F


def process_noise_covariance(
    dt: float,
    acceleration_std: float,
):

    sigma2 = (
        acceleration_std**2
    )

    Q = np.zeros(
        (
            6,
            6,
        ),
        dtype=float,
    )

    for axis in range(3):

        p = axis

        v = (
            axis + 3
        )

        Q[p, p] = (
            0.25
            * dt**4
            * sigma2
        )

        Q[p, v] = (
            0.5
            * dt**3
            * sigma2
        )

        Q[v, p] = (
            0.5
            * dt**3
            * sigma2
        )

        Q[v, v] = (
            dt**2
            * sigma2
        )

    return Q


def symmetrize_psd(
    matrix: np.ndarray,
    eps: float,
):

    matrix = (
        0.5
        *
        (
            matrix
            +
            matrix.T
        )
    )

    eigenvalues, eigenvectors = (
        np.linalg.eigh(
            matrix
        )
    )

    eigenvalues = np.maximum(
        eigenvalues,
        eps,
    )

    return (
        eigenvectors
        @ np.diag(
            eigenvalues
        )
        @ eigenvectors.T
    )


def stable_inverse(
    matrix: np.ndarray,
):

    try:

        return np.linalg.inv(
            matrix
        )

    except np.linalg.LinAlgError:

        return np.linalg.pinv(
            matrix
        )


def doppler_measurement_one(
    target_state: np.ndarray,
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
    parameters: UKFParameters,
):

    wavelength = (
        C_LIGHT_MPS
        /
        parameters.carrier_frequency_hz
    )

    target_position = (
        target_state[:3]
    )

    target_velocity = (
        target_state[3:]
    )

    relative_position = (
        target_position
        -
        observer_position
    )

    distance = max(
        float(
            np.linalg.norm(
                relative_position
            )
        ),
        parameters.range_eps_m,
    )

    los = (
        relative_position
        /
        distance
    )

    relative_velocity = (
        target_velocity
        -
        observer_velocity
    )

    return float(
        -(1.0 / wavelength)
        *
        np.dot(
            relative_velocity,
            los,
        )
    )


def measurement_function(
    target_state: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    parameters: UKFParameters,
):

    num_observers = (
        observer_positions.shape[0]
    )

    z = np.zeros(
        num_observers,
        dtype=float,
    )

    for i in range(
        num_observers
    ):

        z[i] = (
            doppler_measurement_one(
                target_state,
                observer_positions[i],
                observer_velocities[i],
                parameters,
            )
        )

    return z


def initialize_ukf(
    initial_mean: np.ndarray,
    parameters: UKFParameters,
):

    initial_mean = np.asarray(
        initial_mean,
        dtype=float,
    )

    if initial_mean.shape != (6,):

        raise ValueError(
            "UKF initial mean must have shape (6,)."
        )

    covariance = np.diag([
        parameters.initial_position_std_m**2,
        parameters.initial_position_std_m**2,
        parameters.initial_position_std_m**2,

        parameters.initial_velocity_std_mps**2,
        parameters.initial_velocity_std_mps**2,
        parameters.initial_velocity_std_mps**2,
    ])

    return UKFState(
        mean=initial_mean.copy(),
        covariance=covariance,
    )


def ukf_weights(
    dimension: int,
    parameters: UKFParameters,
):

    lam = (
        parameters.alpha**2
        *
        (
            dimension
            +
            parameters.kappa
        )
        -
        dimension
    )

    scale = (
        dimension
        +
        lam
    )

    wm = np.full(
        2 * dimension + 1,
        1.0
        /
        (
            2.0
            * scale
        ),
    )

    wc = (
        wm.copy()
    )

    wm[0] = (
        lam
        /
        scale
    )

    wc[0] = (
        lam
        /
        scale
        +
        (
            1.0
            -
            parameters.alpha**2
            +
            parameters.beta
        )
    )

    return (
        lam,
        wm,
        wc,
    )


def sigma_points(
    mean: np.ndarray,
    covariance: np.ndarray,
    parameters: UKFParameters,
):

    dimension = len(
        mean
    )

    (
        lam,
        _,
        _,
    ) = ukf_weights(
        dimension,
        parameters,
    )

    scale = (
        dimension
        +
        lam
    )

    covariance = (
        symmetrize_psd(
            covariance,
            parameters.covariance_eps,
        )
    )

    try:

        root = (
            np.linalg.cholesky(
                scale
                *
                (
                    covariance
                    +
                    parameters.covariance_eps
                    * np.eye(
                        dimension
                    )
                )
            )
        )

    except np.linalg.LinAlgError:

        eigenvalues, eigenvectors = (
            np.linalg.eigh(
                covariance
            )
        )

        eigenvalues = np.maximum(
            eigenvalues,
            parameters.covariance_eps,
        )

        root = (
            np.sqrt(
                scale
            )
            *
            eigenvectors
            @ np.diag(
                np.sqrt(
                    eigenvalues
                )
            )
        )

    points = np.zeros(
        (
            2 * dimension + 1,
            dimension,
        ),
        dtype=float,
    )

    points[0] = (
        mean
    )

    for i in range(
        dimension
    ):

        points[
            i + 1
        ] = (
            mean
            +
            root[:, i]
        )

        points[
            dimension + i + 1
        ] = (
            mean
            -
            root[:, i]
        )

    return points


def ukf_predict(
    state: UKFState,
    dt: float,
    parameters: UKFParameters,
):

    F = (
        state_transition_matrix(
            dt
        )
    )

    Q = (
        process_noise_covariance(
            dt,
            parameters.process_accel_std_mps2,
        )
    )

    dimension = len(
        state.mean
    )

    (
        _,
        wm,
        wc,
    ) = ukf_weights(
        dimension,
        parameters,
    )

    points = (
        sigma_points(
            state.mean,
            state.covariance,
            parameters,
        )
    )

    propagated = (
        points
        @ F.T
    )

    predicted_mean = np.sum(
        wm[:, None]
        *
        propagated,
        axis=0,
    )

    predicted_covariance = (
        Q.copy()
    )

    for j in range(
        len(
            propagated
        )
    ):

        difference = (
            propagated[j]
            -
            predicted_mean
        )

        predicted_covariance += (
            wc[j]
            *
            np.outer(
                difference,
                difference,
            )
        )

    predicted_covariance = (
        symmetrize_psd(
            predicted_covariance,
            parameters.covariance_eps,
        )
    )

    return UKFState(
        mean=predicted_mean,
        covariance=predicted_covariance,
    )


def ukf_measurement_update(
    predicted_state: UKFState,
    measurement: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    parameters: UKFParameters,
):

    dimension = len(
        predicted_state.mean
    )

    num_observers = (
        observer_positions.shape[0]
    )

    (
        _,
        wm,
        wc,
    ) = ukf_weights(
        dimension,
        parameters,
    )

    points = (
        sigma_points(
            predicted_state.mean,
            predicted_state.covariance,
            parameters,
        )
    )

    measurement_points = np.zeros(
        (
            len(
                points
            ),
            num_observers,
        ),
        dtype=float,
    )

    for j in range(
        len(
            points
        )
    ):

        measurement_points[j] = (
            measurement_function(
                points[j],
                observer_positions,
                observer_velocities,
                parameters,
            )
        )

    predicted_measurement = (
        np.sum(
            wm[:, None]
            *
            measurement_points,
            axis=0,
        )
    )

    R = (
        parameters.doppler_noise_std_hz**2
        *
        np.eye(
            num_observers
        )
    )

    innovation_covariance = (
        R.copy()
    )

    cross_covariance = np.zeros(
        (
            dimension,
            num_observers,
        ),
        dtype=float,
    )

    for j in range(
        len(
            points
        )
    ):

        dx = (
            points[j]
            -
            predicted_state.mean
        )

        dz = (
            measurement_points[j]
            -
            predicted_measurement
        )

        innovation_covariance += (
            wc[j]
            *
            np.outer(
                dz,
                dz,
            )
        )

        cross_covariance += (
            wc[j]
            *
            np.outer(
                dx,
                dz,
            )
        )

    innovation_covariance = (
        symmetrize_psd(
            innovation_covariance,
            parameters.covariance_eps,
        )
    )

    innovation = (
        measurement
        -
        predicted_measurement
    )

    S_inverse = (
        stable_inverse(
            innovation_covariance
        )
    )

    nis = float(
        innovation.T
        @ S_inverse
        @ innovation
    )

    innovation_rmse = float(
        np.sqrt(
            np.mean(
                innovation**2
            )
        )
    )

    accepted = (
        not parameters.enable_nis_gate
        or
        nis <= parameters.nis_gate
    )

    if accepted:

        gain = (
            cross_covariance
            @ S_inverse
        )

        updated_mean = (
            predicted_state.mean
            +
            gain
            @ innovation
        )

        updated_covariance = (
            predicted_state.covariance
            -
            gain
            @ innovation_covariance
            @ gain.T
        )

        updated_covariance = (
            symmetrize_psd(
                updated_covariance,
                parameters.covariance_eps,
            )
        )

    else:

        updated_mean = (
            predicted_state.mean.copy()
        )

        updated_covariance = (
            predicted_state.covariance.copy()
        )

    return UKFUpdateResult(
        state=UKFState(
            mean=updated_mean,
            covariance=updated_covariance,
        ),

        predicted_mean=(
            predicted_state.mean.copy()
        ),

        predicted_covariance=(
            predicted_state.covariance.copy()
        ),

        predicted_measurement=(
            predicted_measurement
        ),

        innovation=(
            innovation
        ),

        innovation_covariance=(
            innovation_covariance
        ),

        nis=(
            nis
        ),

        accepted=(
            accepted
        ),

        innovation_rmse_hz=(
            innovation_rmse
        ),
    )


def ukf_step(
    state: UKFState,
    measurement: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    dt: float,
    parameters: UKFParameters,
):

    predicted = (
        ukf_predict(
            state,
            dt,
            parameters,
        )
    )

    return ukf_measurement_update(
        predicted,
        measurement,
        observer_positions,
        observer_velocities,
        parameters,
    )
from __future__ import annotations

from dataclasses import dataclass

import casadi as ca
import numpy as np


SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass
class CasadiTrajectoryResult:

    success: bool

    positions: np.ndarray
    velocities: np.ndarray
    accelerations: np.ndarray

    time: np.ndarray

    running_logdet: np.ndarray
    min_eigenvalue: np.ndarray

    information_objective: float
    control_effort: float
    total_objective: float

    solver_iterations: int


# ==============================================================
# Doppler Jacobian in CasADi
# ==============================================================

def doppler_jacobian_casadi(
    target_p0,
    target_velocity,
    observer_position,
    observer_velocity,
    elapsed_time,
    wavelength,
):

    target_position = (
        target_p0
        + target_velocity
        * elapsed_time
    )

    relative_position = (
        target_position
        - observer_position
    )

    rho = ca.sqrt(
        ca.dot(
            relative_position,
            relative_position,
        )
    )

    u = (
        relative_position
        / rho
    )

    q = (
        target_velocity
        - observer_velocity
    )

    P = (
        ca.DM.eye(3)
        - ca.mtimes(
            u,
            u.T,
        )
    )

    dh_dp = (
        -1.0
        / (
            wavelength
            * rho
        )
        * ca.mtimes(
            q.T,
            P,
        )
    )

    dh_dv = (
        -1.0
        / wavelength
        * (
            u.T
            + elapsed_time
            / rho
            * ca.mtimes(
                q.T,
                P,
            )
        )
    )

    return ca.horzcat(
        dh_dp,
        dh_dv,
    )


# ==============================================================
# Main OCP
# ==============================================================

def solve_doppler_information_ocp(
    *,
    initial_positions: np.ndarray,
    initial_velocities: np.ndarray,
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    carrier_frequency_hz: float,
    noise_std_hz: float,
    horizon_s: float,
    num_intervals: int,
    max_acceleration_mps2: float,
    current_time_s: float = 0.0,
    prior_information: np.ndarray | None = None,
    max_speed_mps: float,
    gamma_control: float = 0.0,
    position_scale_m: float = 100.0,
    velocity_scale_mps: float = 10.0,
    regularization: float = 1e-6,
) -> CasadiTrajectoryResult:

    initial_positions = np.asarray(
        initial_positions,
        dtype=float,
    )

    initial_velocities = np.asarray(
        initial_velocities,
        dtype=float,
    )

    target_position = np.asarray(
        target_position,
        dtype=float,
    )

    target_velocity = np.asarray(
        target_velocity,
        dtype=float,
    )

    num_uavs = (
        initial_positions.shape[0]
    )

    if num_uavs != 3:
        raise ValueError(
            "This first OCP expects exactly 3 UAVs."
        )

    K = int(
        num_intervals
    )

    dt = (
        float(horizon_s)
        / K
    )

    wavelength = (
        SPEED_OF_LIGHT_MPS
        / float(
            carrier_frequency_hz
        )
    )

    sigma2 = (
        float(noise_std_hz) ** 2
    )

    # ----------------------------------------------------------
    # State scaling
    #
    # x = S x_scaled
    # ----------------------------------------------------------

    S = ca.DM(
        np.diag([
            position_scale_m,
            position_scale_m,
            position_scale_m,
            velocity_scale_mps,
            velocity_scale_mps,
            velocity_scale_mps,
        ])
    )

    opti = ca.Opti()

    # ----------------------------------------------------------
    # Decision variables
    #
    # X[i] : 6 x (K+1)
    # U[i] : 3 x K
    # ----------------------------------------------------------

    X = [
        opti.variable(
            6,
            K + 1,
        )
        for _ in range(
            num_uavs
        )
    ]

    U = [
        opti.variable(
            3,
            K,
        )
        for _ in range(
            num_uavs
        )
    ]

    # ----------------------------------------------------------
    # Initial conditions
    # ----------------------------------------------------------

    for i in range(
        num_uavs
    ):

        x0 = np.concatenate([
            initial_positions[i],
            initial_velocities[i],
        ])

        opti.subject_to(
            X[i][:, 0]
            == x0
        )

    # ----------------------------------------------------------
    # Multiple-shooting dynamics
    # ----------------------------------------------------------

    for i in range(
        num_uavs
    ):

        for k in range(
            K
        ):

            p_k = X[i][0:3, k]
            v_k = X[i][3:6, k]
            a_k = U[i][:, k]

            p_next = (
                p_k
                + dt * v_k
                + 0.5
                * dt**2
                * a_k
            )

            v_next = (
                v_k
                + dt
                * a_k
            )

            opti.subject_to(
                X[i][0:3, k + 1]
                == p_next
            )

            opti.subject_to(
                X[i][3:6, k + 1]
                == v_next
            )

            # ----------------------------------------------
            # Physical acceleration magnitude constraint
            # ----------------------------------------------

            opti.subject_to(
                ca.sumsqr(
                    a_k
                )
                <=
                max_acceleration_mps2**2
            )

        # --------------------------------------------------
        # Speed constraint at every shooting node
        # --------------------------------------------------

        for k in range(
            1,
            K + 1,
        ):

            opti.subject_to(
                ca.sumsqr(
                    X[i][3:6, k]
                )
                <=
                max_speed_mps**2
            )

    # ----------------------------------------------------------
    # FIM accumulation and running objective
    # ----------------------------------------------------------

    if prior_information is None:

        J = (
            regularization
            * ca.DM.eye(6)
        )

    else:

        J = ca.DM(
            prior_information
        )

    information_objective = 0

    control_effort = 0

    target_p0_dm = ca.DM(
        target_position
    )

    target_v_dm = ca.DM(
        target_velocity
    )

    for k in range(
        1,
        K + 1,
    ):

        elapsed_time = (
            k * dt
        )

        for i in range(
            num_uavs
        ):

            observer_position = (
                X[i][0:3, k]
            )

            observer_velocity = (
                X[i][3:6, k]
            )

            H = (
                doppler_jacobian_casadi(
                    target_p0=(
                        target_p0_dm
                    ),
                    target_velocity=(
                        target_v_dm
                    ),
                    observer_position=(
                        observer_position
                    ),
                    observer_velocity=(
                        observer_velocity
                    ),
                    elapsed_time=(
                        elapsed_time
                    ),
                    wavelength=(
                        wavelength
                    ),
                )
            )

            H_scaled = (
                ca.mtimes(
                    H,
                    S,
                )
            )

            J = (
                J
                + ca.mtimes(
                    H_scaled.T,
                    H_scaled,
                )
                / sigma2
            )

        # --------------------------------------------------
        # Running D-optimal information
        # --------------------------------------------------

        information_objective += (
            dt
            * ca.log(
                ca.det(
                    J
                )
            )
        )

        # --------------------------------------------------
        # Control effort
        # --------------------------------------------------

        for i in range(
            num_uavs
        ):

            control_effort += (
                dt
                * ca.sumsqr(
                    U[i][:, k - 1]
                )
            )

    # ----------------------------------------------------------
    # Minimize negative information + maneuver cost
    # ----------------------------------------------------------

    cost = (
        -information_objective
        + gamma_control
        * control_effort
    )

    opti.minimize(
        cost
    )

    # ----------------------------------------------------------
    # Initial guess:
    # constant-velocity motion
    # ----------------------------------------------------------

    for i in range(
        num_uavs
    ):

        for k in range(
            K + 1
        ):

            t_k = (
                k * dt
            )

            p_guess = (
                initial_positions[i]
                + initial_velocities[i]
                * t_k
            )

            opti.set_initial(
                X[i][0:3, k],
                p_guess,
            )

            opti.set_initial(
                X[i][3:6, k],
                initial_velocities[i],
            )

        opti.set_initial(
            U[i],
            0.0,
        )

    # ----------------------------------------------------------
    # IPOPT
    # ----------------------------------------------------------

    p_opts = {
        "expand": True,
    }

    s_opts = {
        "max_iter": 1000,
        "tol": 1e-7,
        "acceptable_tol": 1e-6,
        "print_level": 5,
    }

    opti.solver(
        "ipopt",
        p_opts,
        s_opts,
    )

    try:

        solution = (
            opti.solve()
        )

    except RuntimeError as error:

        stats = (
            opti.stats()
        )

        print()
        print("=" * 80)
        print(
            "OCP SOLVER FAILURE"
        )
        print("=" * 80)

        print(
            f"Return status: "
            f"{stats.get('return_status', 'unknown')}"
        )

        print()

        for i in range(
            num_uavs
        ):

            initial_velocity = (
                initial_velocities[i]
            )

            print(
                f"UAV {i + 1}"
            )

            print(
                f"  Initial position : "
                f"{initial_positions[i]}"
            )

            print(
                f"  Initial velocity : "
                f"{initial_velocity}"
            )

            print(
                f"  Initial speed    : "
                f"{np.linalg.norm(initial_velocity):.9f} m/s"
            )

        print()

        print(
            f"Speed limit        : "
            f"{max_speed_mps:.9f} m/s"
        )

        print(
            f"Acceleration limit : "
            f"{max_acceleration_mps2:.9f} m/s^2"
        )

        print()

        raise RuntimeError(
            "Doppler information OCP failed: "
            f"{stats.get('return_status', 'unknown')}"
        ) from error

    # ----------------------------------------------------------
    # Extract solution
    # ----------------------------------------------------------

    positions = np.zeros(
        (
            num_uavs,
            K + 1,
            3,
        )
    )

    velocities = np.zeros_like(
        positions
    )

    accelerations = np.zeros(
        (
            num_uavs,
            K,
            3,
        )
    )

    for i in range(
        num_uavs
    ):

        X_value = np.asarray(
            solution.value(
                X[i]
            )
        )

        U_value = np.asarray(
            solution.value(
                U[i]
            )
        )

        positions[i] = (
            X_value[
                0:3,
                :,
            ].T
        )

        velocities[i] = (
            X_value[
                3:6,
                :,
            ].T
        )

        accelerations[i] = (
            U_value.T
        )

    # ----------------------------------------------------------
    # Recompute FIM metrics numerically
    # ----------------------------------------------------------

    from rid_localization.planning.doppler_information import (
        doppler_state_jacobian,
    )

    S_np = np.diag([
        position_scale_m,
        position_scale_m,
        position_scale_m,
        velocity_scale_mps,
        velocity_scale_mps,
        velocity_scale_mps,
    ])

    J_np = (
        regularization
        * np.eye(6)
    )

    running_logdet = []
    min_eigenvalue = []

    for k in range(
        1,
        K + 1,
    ):

        elapsed_time = (
            k * dt
        )

        for i in range(
            num_uavs
        ):

            H = (
                doppler_state_jacobian(
                    initial_target_position=(
                        target_position
                    ),
                    target_velocity=(
                        target_velocity
                    ),
                    observer_position=(
                        positions[i, k]
                    ),
                    observer_velocity=(
                        velocities[i, k]
                    ),
                    elapsed_time_s=(
                        elapsed_time
                    ),
                    carrier_frequency_hz=(
                        carrier_frequency_hz
                    ),
                )
            )

            Hs = H @ S_np

            J_np += (
                Hs.T
                @ Hs
                / sigma2
            )

        sign, logdet = (
            np.linalg.slogdet(
                J_np
            )
        )

        running_logdet.append(
            logdet
            if sign > 0
            else np.nan
        )

        eigenvalues = (
            np.linalg.eigvalsh(
                J_np
            )
        )

        min_eigenvalue.append(
            eigenvalues[0]
        )

    # ----------------------------------------------------------
    # Actual numerical objective components
    # ----------------------------------------------------------

    information_value = float(
        np.sum(
            running_logdet
        )
        * dt
    )

    control_effort_value = float(
        dt
        * np.sum(
            accelerations**2
        )
    )

    total_value = (
        information_value
        - gamma_control
        * control_effort_value
    )

    stats = (
        opti.stats()
    )

    return CasadiTrajectoryResult(
        success=True,

        positions=positions,
        velocities=velocities,
        accelerations=accelerations,

        time=np.linspace(
            0.0,
            horizon_s,
            K + 1,
        ),

        running_logdet=np.asarray(
            running_logdet
        ),

        min_eigenvalue=np.asarray(
            min_eigenvalue
        ),

        information_objective=(
            information_value
        ),

        control_effort=(
            control_effort_value
        ),

        total_objective=(
            total_value
        ),

        solver_iterations=int(
            stats[
                "iter_count"
            ]
        ),
    )
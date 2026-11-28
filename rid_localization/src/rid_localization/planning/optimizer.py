from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import minimize

from rid_localization.planning.objective import (
    d_optimal_running_objective,
)
from rid_localization.planning.point_mass import (
    PointMassModel,
    PointMassState,
)
from rid_localization.planning.trajectory_parameterization import (
    rollout_multi_uav,
    unpack_accelerations,
)


@dataclass
class TrajectoryOptimizationResult:
    """
    Result of the multi-UAV Doppler trajectory optimization.
    """

    success: bool
    message: str

    objective_value: float

    accelerations: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray

    iterations: int
    function_evaluations: int


def optimize_doppler_trajectories(
    *,
    model: PointMassModel,
    initial_states: list[PointMassState],
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    carrier_frequency_hz: float,
    noise_std_hz: float,
    horizon_s: float,
    dt: float,
    position_scale_m: float = 100.0,
    velocity_scale_mps: float = 10.0,
    regularization: float = 1e-6,
    initial_guess: np.ndarray | None = None,
) -> TrajectoryOptimizationResult:
    """
    Optimize the acceleration trajectories of all observer UAVs
    over a finite prediction horizon.

    The objective is the running D-optimal information criterion:

        integral log det(J(t) + eps I) dt

    where J(t) is the accumulated, state-scaled Doppler Fisher
    information matrix.

    The optimization variables are piecewise-constant 3-D
    accelerations for each observer UAV.
    """

    # ==========================================================
    # Basic dimensions
    # ==========================================================

    num_uavs = len(
        initial_states
    )

    if num_uavs < 1:
        raise ValueError(
            "At least one observer UAV is required."
        )

    horizon_s = float(
        horizon_s
    )

    dt = float(
        dt
    )

    if horizon_s <= 0.0:
        raise ValueError(
            "horizon_s must be positive."
        )

    if dt <= 0.0:
        raise ValueError(
            "dt must be positive."
        )

    num_steps = int(
        round(
            horizon_s
            / dt
        )
    )

    if num_steps < 1:
        raise ValueError(
            "Planning horizon must contain "
            "at least one control interval."
        )

    num_variables = (
        num_uavs
        * num_steps
        * 3
    )

    # ==========================================================
    # Initial guess
    # ==========================================================

    if initial_guess is None:

        # Zero acceleration means the initial optimizer guess
        # simply continues the current UAV velocities.
        x0 = np.zeros(
            num_variables,
            dtype=float,
        )

    else:

        x0 = np.asarray(
            initial_guess,
            dtype=float,
        ).reshape(
            -1
        )

        if x0.size != num_variables:

            raise ValueError(
                "initial_guess has incorrect size. "
                f"Expected {num_variables}, "
                f"received {x0.size}."
            )

    # ==========================================================
    # Control bounds
    #
    # First implementation:
    #
    #     -a_max <= a_x,a_y,a_z <= a_max
    #
    # for every UAV and control interval.
    # ==========================================================

    a_max = float(
        model.max_acceleration
    )

    bounds = [
        (
            -a_max,
            a_max,
        )
        for _ in range(
            num_variables
        )
    ]

    # ==========================================================
    # Objective wrapper
    #
    # scipy.optimize.minimize expects a function:
    #
    #     objective(x)
    #
    # so all other problem data are captured here.
    # ==========================================================

    def objective(
        decision_vector: np.ndarray,
    ) -> float:

        return (
            d_optimal_running_objective(
                decision_vector,

                model=model,

                initial_states=(
                    initial_states
                ),

                target_position=(
                    target_position
                ),

                target_velocity=(
                    target_velocity
                ),

                carrier_frequency_hz=(
                    carrier_frequency_hz
                ),

                noise_std_hz=(
                    noise_std_hz
                ),

                num_steps=(
                    num_steps
                ),

                dt=dt,

                position_scale_m=(
                    position_scale_m
                ),

                velocity_scale_mps=(
                    velocity_scale_mps
                ),

                regularization=(
                    regularization
                ),
            )
        )

    # ==========================================================
    # Nonlinear optimization
    # ==========================================================

    result = minimize(
        fun=objective,
        x0=x0,
        method="L-BFGS-B",
        bounds=bounds,
        options={
            "maxiter": 300,
            "ftol": 1e-9,
            "gtol": 1e-6,
            "maxls": 30,
        },
    )

    # ==========================================================
    # Recover optimized control trajectories
    # ==========================================================

    accelerations = (
        unpack_accelerations(
            decision_vector=(
                result.x
            ),
            num_uavs=num_uavs,
            num_steps=num_steps,
        )
    )

    # ==========================================================
    # Recover optimized UAV trajectories
    # ==========================================================

    (
        positions,
        velocities,
    ) = rollout_multi_uav(
        model=model,
        initial_states=initial_states,
        accelerations=accelerations,
        dt=dt,
    )

    # ==========================================================
    # Return
    # ==========================================================

    return TrajectoryOptimizationResult(

        success=bool(
            result.success
        ),

        message=str(
            result.message
        ),

        # objective() returns the negative information objective
        # because SciPy performs minimization.
        objective_value=float(
            -result.fun
        ),

        accelerations=(
            accelerations
        ),

        positions=(
            positions
        ),

        velocities=(
            velocities
        ),

        iterations=int(
            result.nit
        ),

        function_evaluations=int(
            result.nfev
        ),
    )
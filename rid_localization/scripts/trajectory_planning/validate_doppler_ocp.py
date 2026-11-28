from __future__ import annotations

import time

import numpy as np

from rid_localization.planning.casadi_doppler_ocp import (
    solve_doppler_information_ocp,
)


def main():

    # ==========================================================
    # Scenario
    # ==============================================================

    initial_positions = np.array([
        [180.0,    0.0,   80.0],
        [-90.0,  155.9,  120.0],
        [-90.0, -155.9,  140.0],
    ])

    initial_velocities = np.array([
        [0.0,   10.0, 0.0],
        [-8.66, -5.0, 0.0],
        [8.66,  -5.0, 0.0],
    ])

    target_position = np.array([
        0.0,
        0.0,
        100.0,
    ])

    target_velocity = np.array([
        4.0,
        2.0,
        0.2,
    ])

    carrier_frequency_hz = 2.437e9

    noise_std_hz = 1.0

    horizon_s = 5.0

    num_intervals = 10

    max_acceleration_mps2 = 3.0

    max_speed_mps = 20.0

    # ----------------------------------------------------------
    # First validation:
    # pure information maximization.
    # ----------------------------------------------------------

    gamma_control = 0.0

    print()
    print("=" * 88)
    print(
        "CASADI / IPOPT DOPPLER OCP VALIDATION"
    )
    print("=" * 88)

    print(
        f"UAVs               : "
        f"{len(initial_positions)}"
    )

    print(
        f"Horizon             : "
        f"{horizon_s:.2f} s"
    )

    print(
        f"Intervals           : "
        f"{num_intervals}"
    )

    print(
        f"dt                  : "
        f"{horizon_s / num_intervals:.3f} s"
    )

    print(
        f"Max acceleration    : "
        f"{max_acceleration_mps2:.2f} m/s^2"
    )

    print(
        f"Max speed           : "
        f"{max_speed_mps:.2f} m/s"
    )

    print(
        f"Doppler sigma       : "
        f"{noise_std_hz:.2f} Hz"
    )

    print(
        f"Control penalty     : "
        f"{gamma_control:.6f}"
    )

    print()

    # ==========================================================
    # Solve
    # ==============================================================

    start = time.perf_counter()

    result = solve_doppler_information_ocp(

        initial_positions=(
            initial_positions
        ),

        initial_velocities=(
            initial_velocities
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

        horizon_s=(
            horizon_s
        ),

        num_intervals=(
            num_intervals
        ),

        max_acceleration_mps2=(
            max_acceleration_mps2
        ),

        max_speed_mps=(
            max_speed_mps
        ),

        gamma_control=(
            gamma_control
        ),

        position_scale_m=100.0,

        velocity_scale_mps=10.0,

        regularization=1e-6,
    )

    elapsed = (
        time.perf_counter()
        - start
    )

    # ==========================================================
    # Basic result
    # ==============================================================

    print("=" * 88)
    print("SOLVER RESULT")
    print("=" * 88)

    print(
        f"Success             : "
        f"{result.success}"
    )

    print(
        f"Iterations          : "
        f"{result.solver_iterations}"
    )

    print(
        f"Solve time          : "
        f"{elapsed:.3f} s"
    )

    print(
        f"Information objective: "
        f"{result.information_objective:.6f}"
    )

    print(
        f"Control effort      : "
        f"{result.control_effort:.6f}"
    )

    print(
        f"Total objective     : "
        f"{result.total_objective:.6f}"
    )

    # ==========================================================
    # Constraint checks
    # ==============================================================

    acceleration_norms = (
        np.linalg.norm(
            result.accelerations,
            axis=2,
        )
    )

    velocity_norms = (
        np.linalg.norm(
            result.velocities,
            axis=2,
        )
    )

    max_acceleration = float(
        np.max(
            acceleration_norms
        )
    )

    max_speed = float(
        np.max(
            velocity_norms
        )
    )

    acceleration_violation = (
        max(
            0.0,
            max_acceleration
            - max_acceleration_mps2
        )
    )

    speed_violation = (
        max(
            0.0,
            max_speed
            - max_speed_mps
        )
    )

    print()
    print("=" * 88)
    print("CONSTRAINT VALIDATION")
    print("=" * 88)

    print(
        f"Maximum ||a||       : "
        f"{max_acceleration:.8f} m/s^2"
    )

    print(
        f"Acceleration limit  : "
        f"{max_acceleration_mps2:.8f} m/s^2"
    )

    print(
        f"Violation           : "
        f"{acceleration_violation:.3e}"
    )

    print()

    print(
        f"Maximum ||v||       : "
        f"{max_speed:.8f} m/s"
    )

    print(
        f"Speed limit         : "
        f"{max_speed_mps:.8f} m/s"
    )

    print(
        f"Violation           : "
        f"{speed_violation:.3e}"
    )

    # ==========================================================
    # First controls
    # ==============================================================

    print()
    print("=" * 88)
    print("FIRST CONTROL ACTION")
    print("=" * 88)

    for i in range(
        result.accelerations.shape[0]
    ):

        a = (
            result.accelerations[
                i,
                0,
            ]
        )

        magnitude = float(
            np.linalg.norm(a)
        )

        print(
            f"UAV {i + 1}: "
            f"["
            f"{a[0]:8.4f}, "
            f"{a[1]:8.4f}, "
            f"{a[2]:8.4f}"
            f"] m/s^2"
            f" | ||a|| = "
            f"{magnitude:.4f}"
        )

    # ==========================================================
    # Information history
    # ==============================================================

    print()
    print("=" * 88)
    print("INFORMATION HISTORY")
    print("=" * 88)

    print(
        f"{'Time [s]':>12}"
        f"{'log det J':>18}"
        f"{'lambda_min':>20}"
    )

    print("-" * 50)

    measurement_times = (
        result.time[1:]
    )

    for (
        t,
        logdet,
        min_eigenvalue,
    ) in zip(
        measurement_times,
        result.running_logdet,
        result.min_eigenvalue,
    ):

        print(
            f"{t:12.3f}"
            f"{logdet:18.6f}"
            f"{min_eigenvalue:20.6e}"
        )

    # ==========================================================
    # Acceptance criteria
    # ==============================================================

    constraint_pass = (
        acceleration_violation < 1e-5
        and
        speed_violation < 1e-5
    )

    finite_pass = (
        np.all(
            np.isfinite(
                result.positions
            )
        )
        and
        np.all(
            np.isfinite(
                result.velocities
            )
        )
        and
        np.all(
            np.isfinite(
                result.accelerations
            )
        )
        and
        np.all(
            np.isfinite(
                result.running_logdet
            )
        )
    )

    information_pass = (
        result.running_logdet[-1]
        >
        result.running_logdet[0]
    )

    print()
    print("=" * 88)
    print("VALIDATION SUMMARY")
    print("=" * 88)

    print(
        "Finite solution      : "
        + (
            "PASS"
            if finite_pass
            else "FAIL"
        )
    )

    print(
        "Physical constraints : "
        + (
            "PASS"
            if constraint_pass
            else "FAIL"
        )
    )

    print(
        "Information growth   : "
        + (
            "PASS"
            if information_pass
            else "FAIL"
        )
    )

    print()

    if (
        finite_pass
        and constraint_pass
        and information_pass
    ):

        print(
            "PASS: CasADi Doppler OCP "
            "passed initial validation."
        )

    else:

        print(
            "FAIL: CasADi Doppler OCP "
            "requires inspection."
        )


if __name__ == "__main__":
    main()
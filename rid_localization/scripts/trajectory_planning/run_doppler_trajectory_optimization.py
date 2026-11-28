from __future__ import annotations

from pathlib import Path
import time

import matplotlib.pyplot as plt
import numpy as np

from rid_localization.planning.optimizer import (
    optimize_doppler_trajectories,
)
from rid_localization.planning.point_mass import (
    PointMassModel,
    PointMassState,
)


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

OUTPUT_DIR = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "trajectory_planning"
    / "figures"
)


def main():

    # ==========================================================
    # Scenario
    # ==========================================================

    carrier_frequency_hz = (
        2.437e9
    )

    noise_std_hz = 1.0

    horizon_s = 5.0

    dt = 0.5

    # ----------------------------------------------------------
    # Target state
    # ----------------------------------------------------------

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

    # ----------------------------------------------------------
    # Three observer UAVs
    # ----------------------------------------------------------

    initial_states = [

        PointMassState(
            position=np.array([
                180.0,
                0.0,
                80.0,
            ]),
            velocity=np.array([
                0.0,
                10.0,
                0.0,
            ]),
        ),

        PointMassState(
            position=np.array([
                -90.0,
                155.9,
                120.0,
            ]),
            velocity=np.array([
                -8.66,
                -5.0,
                0.0,
            ]),
        ),

        PointMassState(
            position=np.array([
                -90.0,
                -155.9,
                140.0,
            ]),
            velocity=np.array([
                8.66,
                -5.0,
                0.0,
            ]),
        ),
    ]

    # ----------------------------------------------------------
    # Planning model
    # ----------------------------------------------------------

    model = PointMassModel(
        max_acceleration_mps2=3.0,
        max_speed_mps=20.0,
    )

    # ==========================================================
    # Optimize
    # ==========================================================

    print()
    print("=" * 80)
    print(
        "THREE-UAV DOPPLER TRAJECTORY OPTIMIZATION"
    )
    print("=" * 80)

    print(
        f"Horizon           : "
        f"{horizon_s:.2f} s"
    )

    print(
        f"Control interval  : "
        f"{dt:.2f} s"
    )

    print(
        f"Doppler noise     : "
        f"{noise_std_hz:.2f} Hz"
    )

    print(
        f"Max acceleration  : "
        f"{model.max_acceleration:.2f} m/s^2 per axis"
    )

    print()

    start = time.perf_counter()

    result = (
        optimize_doppler_trajectories(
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

            horizon_s=horizon_s,

            dt=dt,

            position_scale_m=100.0,

            velocity_scale_mps=10.0,

            regularization=1e-6,
        )
    )

    elapsed = (
        time.perf_counter()
        - start
    )

    print(
        f"Success           : "
        f"{result.success}"
    )

    print(
        f"Message           : "
        f"{result.message}"
    )

    print(
        f"Iterations        : "
        f"{result.iterations}"
    )

    print(
        f"Running logdet    : "
        f"{result.objective_value:.6f}"
    )

    print(
        f"Optimization time : "
        f"{elapsed:.3f} s"
    )

    # ==========================================================
    # Print first control decision
    # ==========================================================

    print()
    print(
        "First acceleration decision"
    )

    print("-" * 80)

    for i in range(
        len(initial_states)
    ):

        acceleration = (
            result.accelerations[
                i,
                0,
            ]
        )

        print(
            f"UAV {i + 1}: "
            f"["
            f"{acceleration[0]:8.4f}, "
            f"{acceleration[1]:8.4f}, "
            f"{acceleration[2]:8.4f}"
            f"] m/s^2"
        )

    # ==========================================================
    # Plot optimized trajectories
    # ==========================================================

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig = plt.figure(
        figsize=(
            7.0,
            5.0,
        )
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    for i in range(
        len(initial_states)
    ):

        trajectory = (
            result.positions[i]
        )

        ax.plot(
            trajectory[:, 0],
            trajectory[:, 1],
            trajectory[:, 2],
            marker="o",
            markersize=3,
            label=f"UAV {i + 1}",
        )

        ax.scatter(
            trajectory[0, 0],
            trajectory[0, 1],
            trajectory[0, 2],
            marker="^",
            s=50,
        )

    # ----------------------------------------------------------
    # Target trajectory
    # ----------------------------------------------------------

    times = np.arange(
        result.positions.shape[1]
    ) * dt

    target_trajectory = (
        target_position[None, :]
        + times[:, None]
        * target_velocity[None, :]
    )

    ax.plot(
        target_trajectory[:, 0],
        target_trajectory[:, 1],
        target_trajectory[:, 2],
        marker="*",
        markersize=5,
        label="Spoofer",
    )

    ax.set_xlabel(
        "x [m]"
    )

    ax.set_ylabel(
        "y [m]"
    )

    ax.set_zlabel(
        "z [m]"
    )

    ax.set_title(
        "FIM-Optimized Doppler Observer Trajectories"
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    output_path = (
        OUTPUT_DIR
        / "first_optimized_trajectories.png"
    )

    fig.savefig(
        output_path,
        dpi=300,
        bbox_inches="tight",
    )

    plt.close(
        fig
    )

    print()
    print(
        f"Saved figure: "
        f"{output_path}"
    )


if __name__ == "__main__":
    main()
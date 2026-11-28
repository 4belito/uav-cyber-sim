from __future__ import annotations

from pathlib import Path
import shutil
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np

from rid_localization.planning.casadi_doppler_ocp import (
    solve_doppler_information_ocp,
)
from rid_localization.planning.doppler_information import (
    doppler_state_jacobian,
)
from matplotlib.animation import FFMpegWriter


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
    / "animations"
)


# ==============================================================
# Scenario
# ==============================================================

CARRIER_FREQUENCY_HZ = 2.437e9

NOISE_STD_HZ = 1.0

HORIZON_S = 8.0

NUM_INTERVALS = 32

DT = (
    HORIZON_S
    / NUM_INTERVALS
)

MAX_ACCELERATION = 3.0

MAX_SPEED = 20.0

POSITION_SCALE_M = 100.0

VELOCITY_SCALE_MPS = 10.0

REGULARIZATION = 1e-6


INITIAL_POSITIONS = np.array([
    [180.0,    0.0,   80.0],
    [-90.0,  155.9,  120.0],
    [-90.0, -155.9,  140.0],
])

INITIAL_VELOCITIES = np.array([
    [0.0,   10.0, 0.0],
    [-8.66, -5.0, 0.0],
    [8.66,  -5.0, 0.0],
])

TARGET_POSITION = np.array([
    0.0,
    0.0,
    100.0,
])

TARGET_VELOCITY = np.array([
    4.0,
    2.0,
    0.2,
])


# ==============================================================
# Baseline trajectory
# ==============================================================

def build_constant_velocity_baseline():

    time = np.linspace(
        0.0,
        HORIZON_S,
        NUM_INTERVALS + 1,
    )

    positions = np.zeros(
        (
            3,
            NUM_INTERVALS + 1,
            3,
        )
    )

    velocities = np.zeros_like(
        positions
    )

    for i in range(3):

        positions[i] = (
            INITIAL_POSITIONS[i][None, :]
            +
            time[:, None]
            * INITIAL_VELOCITIES[i][None, :]
        )

        velocities[i] = (
            INITIAL_VELOCITIES[i][None, :]
        )

    return (
        time,
        positions,
        velocities,
    )


# ==============================================================
# Information history
# ==============================================================

def calculate_information_history(
    positions,
    velocities,
):

    S = np.diag([
        POSITION_SCALE_M,
        POSITION_SCALE_M,
        POSITION_SCALE_M,
        VELOCITY_SCALE_MPS,
        VELOCITY_SCALE_MPS,
        VELOCITY_SCALE_MPS,
    ])

    J = (
        REGULARIZATION
        * np.eye(6)
    )

    logdet_history = []

    minimum_eigenvalue = []

    for k in range(
        1,
        NUM_INTERVALS + 1,
    ):

        elapsed_time = (
            k * DT
        )

        for i in range(3):

            H = (
                doppler_state_jacobian(
                    initial_target_position=(
                        TARGET_POSITION
                    ),
                    target_velocity=(
                        TARGET_VELOCITY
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
                        CARRIER_FREQUENCY_HZ
                    ),
                )
            )

            H_scaled = (
                H @ S
            )

            J += (
                H_scaled.T
                @ H_scaled
                / NOISE_STD_HZ**2
            )

        sign, logdet = (
            np.linalg.slogdet(
                J
            )
        )

        logdet_history.append(
            logdet
            if sign > 0
            else np.nan
        )

        eigenvalues = (
            np.linalg.eigvalsh(
                J
            )
        )

        minimum_eigenvalue.append(
            eigenvalues[0]
        )

    return (
        np.asarray(
            logdet_history
        ),
        np.asarray(
            minimum_eigenvalue
        ),
    )


# ==============================================================
# Main
# ==============================================================

def main():

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )
    ffmpeg_path = shutil.which("ffmpeg")

    if ffmpeg_path is None:
        raise RuntimeError(
            "FFmpeg was not found on PATH."
        )

    print(
        f"FFmpeg executable: {ffmpeg_path}"
    )
    print()
    print("=" * 80)
    print(
        "GENERATING DOPPLER INFORMATION-PLANNING ANIMATION"
    )
    print("=" * 80)

    # ----------------------------------------------------------
    # Baseline
    # ----------------------------------------------------------

    (
        time,
        baseline_positions,
        baseline_velocities,
    ) = build_constant_velocity_baseline()

    (
        baseline_logdet,
        baseline_lambda_min,
    ) = calculate_information_history(
        baseline_positions,
        baseline_velocities,
    )

    # ----------------------------------------------------------
    # Optimized trajectory
    #
    # Small nonzero gamma keeps the demonstration informative
    # without making the motion unnecessarily violent.
    # ----------------------------------------------------------

    result = (
        solve_doppler_information_ocp(

            initial_positions=(
                INITIAL_POSITIONS
            ),

            initial_velocities=(
                INITIAL_VELOCITIES
            ),

            target_position=(
                TARGET_POSITION
            ),

            target_velocity=(
                TARGET_VELOCITY
            ),

            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),

            noise_std_hz=(
                NOISE_STD_HZ
            ),

            horizon_s=(
                HORIZON_S
            ),

            num_intervals=(
                NUM_INTERVALS
            ),

            max_acceleration_mps2=(
                MAX_ACCELERATION
            ),

            max_speed_mps=(
                MAX_SPEED
            ),

            gamma_control=1e-3,

            position_scale_m=(
                POSITION_SCALE_M
            ),

            velocity_scale_mps=(
                VELOCITY_SCALE_MPS
            ),

            regularization=(
                REGULARIZATION
            ),
        )
    )

    optimized_positions = (
        result.positions
    )

    optimized_velocities = (
        result.velocities
    )

    (
        optimized_logdet,
        optimized_lambda_min,
    ) = calculate_information_history(
        optimized_positions,
        optimized_velocities,
    )

    # ----------------------------------------------------------
    # Target trajectory
    # ----------------------------------------------------------

    target_positions = (
        TARGET_POSITION[None, :]
        +
        time[:, None]
        * TARGET_VELOCITY[None, :]
    )

    # ==========================================================
    # Figure
    # ==============================================================

    fig = plt.figure(
        figsize=(
            12.8,
            7.2,
        )
    )

    ax_baseline = fig.add_axes(
        [
            0.04,
            0.36,
            0.43,
            0.56,
        ],
        projection="3d",
    )

    ax_optimal = fig.add_axes(
        [
            0.53,
            0.36,
            0.43,
            0.56,
        ],
        projection="3d",
    )

    ax_information = fig.add_axes(
        [
            0.10,
            0.08,
            0.80,
            0.20,
        ]
    )

    # ----------------------------------------------------------
    # Common 3-D limits
    # ----------------------------------------------------------

    all_positions = np.concatenate([
        baseline_positions.reshape(
            -1,
            3,
        ),
        optimized_positions.reshape(
            -1,
            3,
        ),
        target_positions,
    ])

    margin = 25.0

    x_min = (
        np.min(
            all_positions[:, 0]
        )
        - margin
    )

    x_max = (
        np.max(
            all_positions[:, 0]
        )
        + margin
    )

    y_min = (
        np.min(
            all_positions[:, 1]
        )
        - margin
    )

    y_max = (
        np.max(
            all_positions[:, 1]
        )
        + margin
    )

    z_min = max(
        0.0,
        np.min(
            all_positions[:, 2]
        )
        - margin,
    )

    z_max = (
        np.max(
            all_positions[:, 2]
        )
        + margin
    )

    for ax in [
        ax_baseline,
        ax_optimal,
    ]:

        ax.set_xlim(
            x_min,
            x_max,
        )

        ax.set_ylim(
            y_min,
            y_max,
        )

        ax.set_zlim(
            z_min,
            z_max,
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

        ax.view_init(
            elev=24,
            azim=-55,
        )

        try:

            ax.set_box_aspect(
                (
                    1.0,
                    1.0,
                    0.55,
                )
            )

        except AttributeError:

            pass

    ax_baseline.set_title(
        "Naive Motion: Constant Velocity"
    )

    ax_optimal.set_title(
        "Information-Aware Motion"
    )

    # ==========================================================
    # Artists
    # ==============================================================

    baseline_lines = []
    baseline_points = []

    optimized_lines = []
    optimized_points = []

    baseline_los = []
    optimized_los = []

    for i in range(3):

        line, = ax_baseline.plot(
            [],
            [],
            [],
            linewidth=2.0,
            label=f"UAV {i + 1}",
        )

        point, = ax_baseline.plot(
            [],
            [],
            [],
            marker="o",
            markersize=7,
            linestyle="None",
        )

        los, = ax_baseline.plot(
            [],
            [],
            [],
            linestyle="--",
            linewidth=1.0,
            alpha=0.5,
        )

        baseline_lines.append(
            line
        )

        baseline_points.append(
            point
        )

        baseline_los.append(
            los
        )

        line, = ax_optimal.plot(
            [],
            [],
            [],
            linewidth=2.0,
            label=f"UAV {i + 1}",
        )

        point, = ax_optimal.plot(
            [],
            [],
            [],
            marker="o",
            markersize=7,
            linestyle="None",
        )

        los, = ax_optimal.plot(
            [],
            [],
            [],
            linestyle="--",
            linewidth=1.0,
            alpha=0.5,
        )

        optimized_lines.append(
            line
        )

        optimized_points.append(
            point
        )

        optimized_los.append(
            los
        )

    baseline_target, = (
        ax_baseline.plot(
            [],
            [],
            [],
            marker="*",
            markersize=13,
            linestyle="None",
            label="Spoofer",
        )
    )

    optimized_target, = (
        ax_optimal.plot(
            [],
            [],
            [],
            marker="*",
            markersize=13,
            linestyle="None",
            label="Spoofer",
        )
    )

    ax_baseline.legend(
        loc="upper left",
        fontsize=8,
        frameon=False,
    )

    ax_optimal.legend(
        loc="upper left",
        fontsize=8,
        frameon=False,
    )

    # ----------------------------------------------------------
    # Information panel
    # ----------------------------------------------------------

    measurement_time = (
        time[1:]
    )

    ax_information.set_xlim(
        0.0,
        HORIZON_S,
    )

    all_logdet = np.concatenate([
        baseline_logdet[
            np.isfinite(
                baseline_logdet
            )
        ],
        optimized_logdet[
            np.isfinite(
                optimized_logdet
            )
        ],
    ])

    ax_information.set_ylim(
        np.min(
            all_logdet
        )
        - 3.0,
        np.max(
            all_logdet
        )
        + 3.0,
    )

    ax_information.set_xlabel(
        "Time [s]"
    )

    ax_information.set_ylabel(
        "log det(FIM)"
    )

    ax_information.set_title(
        "Accumulated Doppler Information"
    )

    ax_information.grid(
        True,
        alpha=0.25,
    )

    baseline_info_line, = (
        ax_information.plot(
            [],
            [],
            linewidth=2.2,
            label="Naive motion",
        )
    )

    optimized_info_line, = (
        ax_information.plot(
            [],
            [],
            linewidth=2.2,
            label="Information-aware",
        )
    )

    ax_information.legend(
        loc="lower right",
        frameon=False,
        ncol=2,
    )

    time_text = fig.text(
        0.5,
        0.965,
        "",
        ha="center",
        va="top",
        fontsize=14,
    )

    # ==========================================================
    # Animation update
    # ==============================================================

    def update(
        frame,
    ):

        target = (
            target_positions[
                frame
            ]
        )

        for i in range(3):

            # ----------------------------------------------
            # Baseline trajectory
            # ----------------------------------------------

            trajectory = (
                baseline_positions[
                    i,
                    : frame + 1,
                ]
            )

            baseline_lines[
                i
            ].set_data(
                trajectory[:, 0],
                trajectory[:, 1],
            )

            baseline_lines[
                i
            ].set_3d_properties(
                trajectory[:, 2]
            )

            current = (
                baseline_positions[
                    i,
                    frame,
                ]
            )

            baseline_points[
                i
            ].set_data(
                [current[0]],
                [current[1]],
            )

            baseline_points[
                i
            ].set_3d_properties(
                [current[2]]
            )

            baseline_los[
                i
            ].set_data(
                [
                    current[0],
                    target[0],
                ],
                [
                    current[1],
                    target[1],
                ],
            )

            baseline_los[
                i
            ].set_3d_properties(
                [
                    current[2],
                    target[2],
                ]
            )

            # ----------------------------------------------
            # Optimized trajectory
            # ----------------------------------------------

            trajectory = (
                optimized_positions[
                    i,
                    : frame + 1,
                ]
            )

            optimized_lines[
                i
            ].set_data(
                trajectory[:, 0],
                trajectory[:, 1],
            )

            optimized_lines[
                i
            ].set_3d_properties(
                trajectory[:, 2]
            )

            current = (
                optimized_positions[
                    i,
                    frame,
                ]
            )

            optimized_points[
                i
            ].set_data(
                [current[0]],
                [current[1]],
            )

            optimized_points[
                i
            ].set_3d_properties(
                [current[2]]
            )

            optimized_los[
                i
            ].set_data(
                [
                    current[0],
                    target[0],
                ],
                [
                    current[1],
                    target[1],
                ],
            )

            optimized_los[
                i
            ].set_3d_properties(
                [
                    current[2],
                    target[2],
                ]
            )

        baseline_target.set_data(
            [target[0]],
            [target[1]],
        )

        baseline_target.set_3d_properties(
            [target[2]]
        )

        optimized_target.set_data(
            [target[0]],
            [target[1]],
        )

        optimized_target.set_3d_properties(
            [target[2]]
        )

        # ----------------------------------------------
        # Information history
        # ----------------------------------------------

        info_count = min(
            frame,
            len(
                measurement_time
            ),
        )

        if info_count > 0:

            baseline_info_line.set_data(
                measurement_time[
                    :info_count
                ],
                baseline_logdet[
                    :info_count
                ],
            )

            optimized_info_line.set_data(
                measurement_time[
                    :info_count
                ],
                optimized_logdet[
                    :info_count
                ],
            )

        time_text.set_text(
            f"t = {time[frame]:.2f} s"
        )

        return (
            baseline_lines
            + baseline_points
            + baseline_los
            + optimized_lines
            + optimized_points
            + optimized_los
            + [
                baseline_target,
                optimized_target,
                baseline_info_line,
                optimized_info_line,
                time_text,
            ]
        )

    animation = FuncAnimation(
        fig,
        update,
        frames=(
            NUM_INTERVALS
            + 1
        ),
        interval=120,
        blit=False,
        repeat=True,
    )

    # ==========================================================
    # Save
    # ==============================================================

    output_path = (
        OUTPUT_DIR
        / "information_aware_vs_naive.mp4"
    )

    print(
        f"Saving: {output_path}"
    )


    writer = FFMpegWriter(
        fps=10,
        codec="libx264",
        bitrate=5000,
        extra_args=[
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
        ],
    )

    animation.save(
        output_path,
        writer=writer,
        dpi=150,
    )

    plt.close(
        fig
    )

    print()
    print(
        "Animation complete."
    )

    print(
        f"Naive final logdet       : "
        f"{baseline_logdet[-1]:.3f}"
    )

    print(
        f"Information-aware logdet : "
        f"{optimized_logdet[-1]:.3f}"
    )

    print(
        f"Information improvement  : "
        f"{optimized_logdet[-1] - baseline_logdet[-1]:.3f}"
    )


if __name__ == "__main__":
    main()
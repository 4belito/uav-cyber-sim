from __future__ import annotations

from pathlib import Path
import shutil

import matplotlib.pyplot as plt
from matplotlib.animation import (
    FuncAnimation,
    FFMpegWriter,
)
import numpy as np


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "trajectory_planning"
)

RUNS_ROOT = (
    RESULTS_ROOT
    / "runs"
)

ANIMATION_ROOT = (
    RESULTS_ROOT
    / "animations"
)


BASELINE_STRATEGY = "circular"

PROPOSED_STRATEGY = "fim_mpc"


# ==============================================================
# Loading
# ==============================================================

def load_strategy(
    name: str,
):

    path = (
        RUNS_ROOT
        / name
        / "trajectory.npz"
    )

    if not path.exists():

        raise FileNotFoundError(
            f"Missing result:\n{path}\n\n"
            "Run run_long_scenario.py first."
        )

    return np.load(
        path
    )


# ==============================================================
# Main
# ==============================================================

def main():

    ffmpeg_path = shutil.which(
        "ffmpeg"
    )

    if ffmpeg_path is None:

        raise RuntimeError(
            "FFmpeg was not found on PATH."
        )

    print(
        f"FFmpeg: {ffmpeg_path}"
    )

    baseline = load_strategy(
        BASELINE_STRATEGY
    )

    proposed = load_strategy(
        PROPOSED_STRATEGY
    )

    time = proposed[
        "time"
    ]

    baseline_positions = (
        baseline[
            "observer_positions"
        ]
    )

    proposed_positions = (
        proposed[
            "observer_positions"
        ]
    )

    target_positions = (
        proposed[
            "target_positions"
        ]
    )

    baseline_logdet = (
        baseline[
            "logdet"
        ]
    )

    proposed_logdet = (
        proposed[
            "logdet"
        ]
    )

    baseline_lambda = (
        baseline[
            "lambda_min"
        ]
    )

    proposed_lambda = (
        proposed[
            "lambda_min"
        ]
    )

    # ==========================================================
    # Downsample animation
    #
    # Simulation is 10 Hz. We do not need 600 video frames.
    # Animate at approximately 2 Hz mission resolution.
    # ==============================================================

    simulation_dt = float(
        np.mean(
            np.diff(
                time
            )
        )
    )

    desired_animation_dt = 0.5

    frame_step = max(
        1,
        int(
            round(
                desired_animation_dt
                / simulation_dt
            )
        ),
    )

    frame_indices = np.arange(
        0,
        len(time),
        frame_step,
    )

    if (
        frame_indices[-1]
        != len(time) - 1
    ):

        frame_indices = np.append(
            frame_indices,
            len(time) - 1,
        )

    # ==========================================================
    # 1920 x 1080 canvas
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
            0.39,
            0.43,
            0.51,
        ],
        projection="3d",
    )

    ax_proposed = fig.add_axes(
        [
            0.53,
            0.39,
            0.43,
            0.51,
        ],
        projection="3d",
    )

    ax_information = fig.add_axes(
        [
            0.08,
            0.08,
            0.39,
            0.21,
        ]
    )

    ax_observability = fig.add_axes(
        [
            0.56,
            0.08,
            0.39,
            0.21,
        ]
    )

    # ==========================================================
    # Common 3-D limits
    # ==============================================================

    all_positions = np.concatenate([
        baseline_positions.reshape(
            -1,
            3,
        ),
        proposed_positions.reshape(
            -1,
            3,
        ),
        target_positions,
    ])

    margin = 30.0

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
        ax_proposed,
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
            elev=25,
            azim=-55,
        )

        ax.set_box_aspect(
            (
                1.0,
                1.0,
                0.55,
            )
        )

    ax_baseline.set_title(
        "Circular Surveillance"
    )

    ax_proposed.set_title(
        "Information-Aware FIM-MPC"
    )

    # ==========================================================
    # 3-D artists
    # ==============================================================

    baseline_lines = []
    baseline_points = []
    baseline_los = []

    proposed_lines = []
    proposed_points = []
    proposed_los = []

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
            linewidth=0.9,
            alpha=0.4,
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

        line, = ax_proposed.plot(
            [],
            [],
            [],
            linewidth=2.0,
            label=f"UAV {i + 1}",
        )

        point, = ax_proposed.plot(
            [],
            [],
            [],
            marker="o",
            markersize=7,
            linestyle="None",
        )

        los, = ax_proposed.plot(
            [],
            [],
            [],
            linestyle="--",
            linewidth=0.9,
            alpha=0.4,
        )

        proposed_lines.append(
            line
        )

        proposed_points.append(
            point
        )

        proposed_los.append(
            los
        )

    baseline_target, = (
        ax_baseline.plot(
            [],
            [],
            [],
            marker="*",
            markersize=14,
            linestyle="None",
            label="Target",
        )
    )

    proposed_target, = (
        ax_proposed.plot(
            [],
            [],
            [],
            marker="*",
            markersize=14,
            linestyle="None",
            label="Target",
        )
    )

    baseline_target_path, = (
        ax_baseline.plot(
            [],
            [],
            [],
            linewidth=2.0,
            alpha=0.7,
        )
    )

    proposed_target_path, = (
        ax_proposed.plot(
            [],
            [],
            [],
            linewidth=2.0,
            alpha=0.7,
        )
    )

    ax_baseline.legend(
        loc="upper left",
        frameon=False,
        fontsize=8,
    )

    ax_proposed.legend(
        loc="upper left",
        frameon=False,
        fontsize=8,
    )

    # ==========================================================
    # Information panel
    # ==============================================================

    ax_information.set_xlim(
        time[0],
        time[-1],
    )

    finite_logdet = np.concatenate([
        baseline_logdet[
            np.isfinite(
                baseline_logdet
            )
        ],
        proposed_logdet[
            np.isfinite(
                proposed_logdet
            )
        ],
    ])

    ax_information.set_ylim(
        np.min(
            finite_logdet
        )
        - 3.0,
        np.max(
            finite_logdet
        )
        + 3.0,
    )

    ax_information.set_title(
        "Accumulated Doppler Information"
    )

    ax_information.set_xlabel(
        "Mission time [s]"
    )

    ax_information.set_ylabel(
        r"$\log\det(\mathbf{J})$"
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
            label="Circular",
        )
    )

    proposed_info_line, = (
        ax_information.plot(
            [],
            [],
            linewidth=2.2,
            label="FIM-MPC",
        )
    )

    ax_information.legend(
        frameon=False,
        fontsize=8,
    )

    # ==========================================================
    # Weakest eigenvalue panel
    # ==============================================================

    ax_observability.set_xlim(
        time[0],
        time[-1],
    )

    positive_values = np.concatenate([
        np.maximum(
            baseline_lambda,
            1e-12,
        ),
        np.maximum(
            proposed_lambda,
            1e-12,
        ),
    ])

    ax_observability.set_ylim(
        np.min(
            positive_values
        )
        * 0.5,
        np.max(
            positive_values
        )
        * 2.0,
    )

    ax_observability.set_yscale(
        "log"
    )

    ax_observability.set_title(
        "Weakest Information Direction"
    )

    ax_observability.set_xlabel(
        "Mission time [s]"
    )

    ax_observability.set_ylabel(
        r"$\lambda_{\min}(\mathbf{J})$"
    )

    ax_observability.grid(
        True,
        alpha=0.25,
    )

    baseline_lambda_line, = (
        ax_observability.plot(
            [],
            [],
            linewidth=2.2,
            label="Circular",
        )
    )

    proposed_lambda_line, = (
        ax_observability.plot(
            [],
            [],
            linewidth=2.2,
            label="FIM-MPC",
        )
    )

    ax_observability.legend(
        frameon=False,
        fontsize=8,
    )

    # ==========================================================
    # Time label
    # ==============================================================

    time_text = fig.text(
        0.5,
        0.96,
        "",
        ha="center",
        va="top",
        fontsize=14,
    )

    # ==========================================================
    # Animation update
    # ==============================================================

    def update(
        animation_frame,
    ):

        k = int(
            frame_indices[
                animation_frame
            ]
        )

        target = (
            target_positions[k]
        )

        # ------------------------------------------------------
        # Target trajectory
        # ------------------------------------------------------

        target_history = (
            target_positions[
                : k + 1
            ]
        )

        for target_path in [
            baseline_target_path,
            proposed_target_path,
        ]:

            target_path.set_data(
                target_history[:, 0],
                target_history[:, 1],
            )

            target_path.set_3d_properties(
                target_history[:, 2]
            )

        # ------------------------------------------------------
        # UAVs
        # ------------------------------------------------------

        for i in range(3):

            # Circular baseline
            trajectory = (
                baseline_positions[
                    : k + 1,
                    i,
                    :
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
                    k,
                    i,
                    :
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

            # FIM-MPC
            trajectory = (
                proposed_positions[
                    : k + 1,
                    i,
                    :
                ]
            )

            proposed_lines[
                i
            ].set_data(
                trajectory[:, 0],
                trajectory[:, 1],
            )

            proposed_lines[
                i
            ].set_3d_properties(
                trajectory[:, 2]
            )

            current = (
                proposed_positions[
                    k,
                    i,
                    :
                ]
            )

            proposed_points[
                i
            ].set_data(
                [current[0]],
                [current[1]],
            )

            proposed_points[
                i
            ].set_3d_properties(
                [current[2]]
            )

            proposed_los[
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

            proposed_los[
                i
            ].set_3d_properties(
                [
                    current[2],
                    target[2],
                ]
            )

        # ------------------------------------------------------
        # Target marker
        # ------------------------------------------------------

        for target_marker in [
            baseline_target,
            proposed_target,
        ]:

            target_marker.set_data(
                [target[0]],
                [target[1]],
            )

            target_marker.set_3d_properties(
                [target[2]]
            )

        # ------------------------------------------------------
        # Information history
        # ------------------------------------------------------

        baseline_info_line.set_data(
            time[: k + 1],
            baseline_logdet[: k + 1],
        )

        proposed_info_line.set_data(
            time[: k + 1],
            proposed_logdet[: k + 1],
        )

        baseline_lambda_line.set_data(
            time[: k + 1],
            np.maximum(
                baseline_lambda[
                    : k + 1
                ],
                1e-12,
            ),
        )

        proposed_lambda_line.set_data(
            time[: k + 1],
            np.maximum(
                proposed_lambda[
                    : k + 1
                ],
                1e-12,
            ),
        )

        time_text.set_text(
            f"Mission time: {time[k]:.1f} s"
        )

        return (
            baseline_lines
            + baseline_points
            + baseline_los
            + proposed_lines
            + proposed_points
            + proposed_los
            + [
                baseline_target,
                proposed_target,
                baseline_target_path,
                proposed_target_path,
                baseline_info_line,
                proposed_info_line,
                baseline_lambda_line,
                proposed_lambda_line,
                time_text,
            ]
        )

    animation = FuncAnimation(
        fig,
        update,
        frames=len(
            frame_indices
        ),
        interval=100,
        blit=False,
        repeat=True,
    )

    # ==========================================================
    # Save 1080p
    # ==============================================================

    ANIMATION_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    output_path = (
        ANIMATION_ROOT
        / "long_scenario_fim_mpc_vs_circular.mp4"
    )

    writer = FFMpegWriter(
        fps=10,
        codec="libx264",
        bitrate=6000,
        extra_args=[
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
        ],
    )

    print()
    print(
        f"Saving animation:\n{output_path}"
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
        f"Circular final logdet : "
        f"{baseline_logdet[-1]:.3f}"
    )

    print(
        f"FIM-MPC final logdet  : "
        f"{proposed_logdet[-1]:.3f}"
    )

    print(
        f"Improvement           : "
        f"{proposed_logdet[-1] - baseline_logdet[-1]:.3f}"
    )


if __name__ == "__main__":
    main()
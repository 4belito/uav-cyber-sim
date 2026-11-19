from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "differential_game"
    / "closed_loop_ukf_suite"
)

RUNS = (
    ROOT
    / "runs"
)

ANIMATIONS = (
    ROOT
    / "animations"
)


CASES = [
    "random_random",
    "optimal_observers",
    "optimal_spoofer",
    "zero_sum",
]


LABELS = {
    "random_random":
        "Random / Random",

    "optimal_observers":
        "Optimal Observer / Random",

    "optimal_spoofer":
        "Random / Evasive",

    "zero_sum":
        "Zero-Sum",
}


def load(case):

    return np.load(
        RUNS
        / case
        / "trajectory.npz",
        allow_pickle=False,
    )


def animate_case(case):

    data = load(
        case
    )

    t = (
        data[
            "time"
        ]
    )

    observers = (
        data[
            "observer_positions"
        ]
    )

    true_spoofer = (
        data[
            "true_spoofer_states"
        ][
            :,
            :3
        ]
    )

    estimated_spoofer = (
        data[
            "estimated_spoofer_states"
        ][
            :,
            :3
        ]
    )

    error = (
        data[
            "position_error_m"
        ]
    )

    fim = (
        data[
            "fim_logdet_accumulated"
        ]
    )

    posterior_information = (
        data[
            "posterior_information"
        ]
    )

    # -----------------------------------------------------------------
    # Axis bounds
    # -----------------------------------------------------------------

    all_positions = np.vstack([
        observers.reshape(
            -1,
            3,
        ),
        true_spoofer,
        estimated_spoofer,
    ])

    minimum = np.min(
        all_positions,
        axis=0,
    )

    maximum = np.max(
        all_positions,
        axis=0,
    )

    padding = (
        0.10
        *
        np.maximum(
            maximum - minimum,
            1.0,
        )
    )

    minimum -= padding

    maximum += padding

    # -----------------------------------------------------------------
    # Figure
    # -----------------------------------------------------------------

    fig = plt.figure(
        figsize=(
            13,
            7,
        )
    )

    ax3d = fig.add_subplot(
        121,
        projection="3d",
    )

    ax_error = fig.add_subplot(
        222
    )

    ax_info = fig.add_subplot(
        224
    )

    # -----------------------------------------------------------------
    # 3-D objects
    # -----------------------------------------------------------------

    observer_lines = []

    observer_points = []

    for i in range(3):

        line, = ax3d.plot(
            [],
            [],
            [],
            label=f"Observer {i + 1}",
        )

        point, = ax3d.plot(
            [],
            [],
            [],
            marker="o",
            linestyle="None",
        )

        observer_lines.append(
            line
        )

        observer_points.append(
            point
        )

    true_line, = ax3d.plot(
        [],
        [],
        [],
        label="True spoofer",
    )

    true_point, = ax3d.plot(
        [],
        [],
        [],
        marker="*",
        markersize=10,
        linestyle="None",
    )

    estimate_line, = ax3d.plot(
        [],
        [],
        [],
        linestyle="--",
        label="UKF estimate",
    )

    estimate_point, = ax3d.plot(
        [],
        [],
        [],
        marker="x",
        markersize=8,
        linestyle="None",
    )

    error_vector, = ax3d.plot(
        [],
        [],
        [],
        linestyle=":",
        label="Estimation error",
    )

    los_lines = []

    for i in range(3):

        line, = ax3d.plot(
            [],
            [],
            [],
            linestyle=":",
            alpha=0.5,
        )

        los_lines.append(
            line
        )

    # -----------------------------------------------------------------
    # Error panel
    # -----------------------------------------------------------------

    error_line, = ax_error.plot(
        [],
        [],
        label="3-D error",
    )

    error_cursor = ax_error.axvline(
        0.0,
        linestyle="--",
        alpha=0.5,
    )

    ax_error.set_xlim(
        t[0],
        t[-1],
    )

    error_max = max(
        float(
            np.nanmax(
                error
            )
        )
        * 1.1,
        1.0,
    )

    ax_error.set_ylim(
        0,
        error_max,
    )

    ax_error.set_xlabel(
        "Time [s]"
    )

    ax_error.set_ylabel(
        "Error [m]"
    )

    ax_error.set_title(
        "UKF Localization Error"
    )

    ax_error.grid(
        True,
        alpha=0.3,
    )

    # -----------------------------------------------------------------
    # Information panel
    # -----------------------------------------------------------------

    fim_line, = ax_info.plot(
        [],
        [],
        label=r"$\log\det J$",
    )

    posterior_line, = ax_info.plot(
        [],
        [],
        linestyle="--",
        label=r"$-\log\det P$",
    )

    info_cursor = ax_info.axvline(
        0.0,
        linestyle="--",
        alpha=0.5,
    )

    ax_info.set_xlim(
        t[0],
        t[-1],
    )

    all_info = np.concatenate([
        fim[
            np.isfinite(
                fim
            )
        ],
        posterior_information[
            np.isfinite(
                posterior_information
            )
        ],
    ])

    if len(
        all_info
    ):

        info_min = (
            np.min(
                all_info
            )
        )

        info_max = (
            np.max(
                all_info
            )
        )

        margin = max(
            0.1
            *
            (
                info_max
                -
                info_min
            ),
            1.0,
        )

        ax_info.set_ylim(
            info_min
            -
            margin,
            info_max
            +
            margin,
        )

    ax_info.set_xlabel(
        "Time [s]"
    )

    ax_info.set_ylabel(
        "Information metric"
    )

    ax_info.set_title(
        "Measurement and Posterior Information"
    )

    ax_info.grid(
        True,
        alpha=0.3,
    )

    ax_info.legend(
        frameon=False,
    )

    # -----------------------------------------------------------------
    # 3-D axis
    # -----------------------------------------------------------------

    ax3d.set_xlim(
        minimum[0],
        maximum[0],
    )

    ax3d.set_ylim(
        minimum[1],
        maximum[1],
    )

    ax3d.set_zlim(
        minimum[2],
        maximum[2],
    )

    ax3d.set_xlabel(
        "x [m]"
    )

    ax3d.set_ylabel(
        "y [m]"
    )

    ax3d.set_zlabel(
        "z [m]"
    )

    ax3d.set_title(
        LABELS[case]
    )

    ax3d.legend(
        frameon=False,
        loc="upper left",
    )

    title = fig.suptitle(
        ""
    )

    # -----------------------------------------------------------------
    # Update
    # -----------------------------------------------------------------

    def update(frame):

        for i in range(3):

            trajectory = (
                observers[
                    :frame + 1,
                    i,
                ]
            )

            observer_lines[i].set_data(
                trajectory[:, 0],
                trajectory[:, 1],
            )

            observer_lines[i].set_3d_properties(
                trajectory[:, 2]
            )

            observer_points[i].set_data(
                [
                    observers[
                        frame,
                        i,
                        0,
                    ]
                ],
                [
                    observers[
                        frame,
                        i,
                        1,
                    ]
                ],
            )

            observer_points[
                i
            ].set_3d_properties(
                [
                    observers[
                        frame,
                        i,
                        2,
                    ]
                ]
            )

            los_lines[i].set_data(
                [
                    observers[
                        frame,
                        i,
                        0,
                    ],
                    true_spoofer[
                        frame,
                        0,
                    ],
                ],
                [
                    observers[
                        frame,
                        i,
                        1,
                    ],
                    true_spoofer[
                        frame,
                        1,
                    ],
                ],
            )

            los_lines[
                i
            ].set_3d_properties(
                [
                    observers[
                        frame,
                        i,
                        2,
                    ],
                    true_spoofer[
                        frame,
                        2,
                    ],
                ]
            )

        # True spoofer
        true_line.set_data(
            true_spoofer[
                :frame + 1,
                0,
            ],
            true_spoofer[
                :frame + 1,
                1,
            ],
        )

        true_line.set_3d_properties(
            true_spoofer[
                :frame + 1,
                2,
            ]
        )

        true_point.set_data(
            [
                true_spoofer[
                    frame,
                    0,
                ]
            ],
            [
                true_spoofer[
                    frame,
                    1,
                ]
            ],
        )

        true_point.set_3d_properties(
            [
                true_spoofer[
                    frame,
                    2,
                ]
            ]
        )

        # UKF estimate
        estimate_line.set_data(
            estimated_spoofer[
                :frame + 1,
                0,
            ],
            estimated_spoofer[
                :frame + 1,
                1,
            ],
        )

        estimate_line.set_3d_properties(
            estimated_spoofer[
                :frame + 1,
                2,
            ]
        )

        estimate_point.set_data(
            [
                estimated_spoofer[
                    frame,
                    0,
                ]
            ],
            [
                estimated_spoofer[
                    frame,
                    1,
                ]
            ],
        )

        estimate_point.set_3d_properties(
            [
                estimated_spoofer[
                    frame,
                    2,
                ]
            ]
        )

        # Error vector
        error_vector.set_data(
            [
                true_spoofer[
                    frame,
                    0,
                ],
                estimated_spoofer[
                    frame,
                    0,
                ],
            ],
            [
                true_spoofer[
                    frame,
                    1,
                ],
                estimated_spoofer[
                    frame,
                    1,
                ],
            ],
        )

        error_vector.set_3d_properties(
            [
                true_spoofer[
                    frame,
                    2,
                ],
                estimated_spoofer[
                    frame,
                    2,
                ],
            ]
        )

        # Error history
        error_line.set_data(
            t[
                :frame + 1
            ],
            error[
                :frame + 1
            ],
        )

        error_cursor.set_xdata(
            [
                t[frame],
                t[frame],
            ]
        )

        # Information
        fim_line.set_data(
            t[
                :frame + 1
            ],
            fim[
                :frame + 1
            ],
        )

        posterior_line.set_data(
            t[
                :frame + 1
            ],
            posterior_information[
                :frame + 1
            ],
        )

        info_cursor.set_xdata(
            [
                t[frame],
                t[frame],
            ]
        )

        title.set_text(
            f"{LABELS[case]} | "
            f"t = {t[frame]:.1f} s | "
            f"error = {error[frame]:.1f} m"
        )

        return []


    animation = FuncAnimation(
        fig,
        update,
        frames=len(
            t
        ),
        interval=100,
        blit=False,
    )

    ANIMATIONS.mkdir(
        parents=True,
        exist_ok=True,
    )

    output = (
        ANIMATIONS
        / f"{case}_ukf.mp4"
    )

    animation.save(
        output,
        writer="ffmpeg",
        fps=8,
        dpi=120,
    )

    plt.close(
        fig
    )

    print(
        f"Saved: {output}"
    )


def main():

    for case in CASES:

        print(
            f"Animating "
            f"{LABELS[case]}..."
        )

        animate_case(
            case
        )


if __name__ == "__main__":
    main()
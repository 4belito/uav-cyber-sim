from __future__ import annotations

from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from rid_localization.visualization.export import (
    save_figure,
)

from rid_localization.visualization.rssi_plots import (
    plot_distance_history,
    plot_rssi_history,
)

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.config.loader import (
    load_config,
)
from rid_localization.visualization.animator import (
    ScenarioAnimator,
)
from rid_localization.visualization.plots import (
    show_diagnostic_plots,
)
# from rid_localization.visualization.rssi_plots import (
#     show_dynamic_rssi_plots,
# )


PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "baseline.yaml"
)


def print_summary(result) -> None:

    print()
    print("=" * 60)
    print("BASELINE SIMULATION")
    print("=" * 60)

    print(
        f"Number of samples : {len(result.time)}"
    )

    print(
        f"Start time        : "
        f"{result.time[0]:.2f} s"
    )

    print(
        f"End time          : "
        f"{result.time[-1]:.2f} s"
    )

    print()

    print("Spoofer")
    print("-" * 60)

    print(
        "Initial position  :",
        result.spoofer_positions[0],
    )

    print(
        "Final position    :",
        result.spoofer_positions[-1],
    )

    spoofer_speed = np.linalg.norm(
        result.spoofer_velocities,
        axis=1,
    )

    print(
        f"Mean speed        : "
        f"{np.mean(spoofer_speed):.3f} m/s"
    )

    print()

    print("Observers")
    print("-" * 60)

    for observer_id in result.observer_positions:

        positions = (
            result.observer_positions[
                observer_id
            ]
        )

        velocities = (
            result.observer_velocities[
                observer_id
            ]
        )

        speed = np.linalg.norm(
            velocities,
            axis=1,
        )

        print()
        print(observer_id)

        print(
            "  Initial position:",
            positions[0],
        )

        print(
            "  Final position  :",
            positions[-1],
        )

        print(
            f"  Mean speed      : "
            f"{np.mean(speed):.3f} m/s"
        )


    print()
    print("RSSI / Range")
    print("-" * 60)

    for observer_id in result.distances:

        distance = result.distances[
            observer_id
        ]

        rssi = result.rssi_dbm[
            observer_id
        ]

        valid_rssi = rssi[
            np.isfinite(rssi)
        ]

        print()
        print(observer_id)

        print(
            f"  Min distance    : "
            f"{np.min(distance):.3f} m"
        )

        print(
            f"  Max distance    : "
            f"{np.max(distance):.3f} m"
        )

        if len(valid_rssi) > 0:

            print(
                f"  Strongest RSSI  : "
                f"{np.max(valid_rssi):.3f} dBm"
            )

            print(
                f"  Weakest RSSI    : "
                f"{np.min(valid_rssi):.3f} dBm"
            )

def main():

    # ----------------------------------------------------------
    # Load experiment configuration
    # ----------------------------------------------------------

    config = load_config(
        CONFIG_PATH
    )

    # ----------------------------------------------------------
    # Construct simulation
    # ----------------------------------------------------------

    simulation = build_simulation(
        config
    )

    # ----------------------------------------------------------
    # Run
    # ----------------------------------------------------------

    result = simulation.run()

    # ----------------------------------------------------------
    # Numerical summary
    # ----------------------------------------------------------

    print_summary(result)

    # ----------------------------------------------------------
    # Presentation-quality RSSI figures
    # ----------------------------------------------------------

    figure_output_dir = (
        PROJECT_ROOT
        / "results"
        / "rssi"
        / "ideal"
        / "figures"
    )

    # Distance history
    fig_distance = plot_distance_history(
        time=result.time,
        distances=result.distances,
    )

    save_figure(
        fig=fig_distance,
        output_dir=figure_output_dir,
        filename="observer_spoofer_distance",
        dpi=250,
    )

    # RSSI history
    fig_rssi = plot_rssi_history(
        time=result.time,
        rssi_dbm=result.rssi_dbm,
    )

    save_figure(
        fig=fig_rssi,
        output_dir=figure_output_dir,
        filename="dynamic_rssi_history",
        dpi=250,
    )

    plt.show()

    # ----------------------------------------------------------
    # RSSI diagnostics
    # ----------------------------------------------------------

    # if result.rssi_dbm:

    #     show_dynamic_rssi_plots(
    #         result
    #     )

    # ----------------------------------------------------------
    # Diagnostic plots
    # ----------------------------------------------------------

    visualization_config = config.get(
        "visualization",
        {},
    )

    if visualization_config.get(
        "diagnostic_plots",
        True,
    ):
        show_diagnostic_plots(
            result
        )

    # ----------------------------------------------------------
    # 3-D animation
    # ----------------------------------------------------------

    if visualization_config.get(
        "animate",
        True,
    ):

        animator = ScenarioAnimator(
            result=result,
            trail_length=visualization_config.get(
                "trail_length",
                100,
            ),
        )

        # Create animation
        animator.create()

        # Save presentation-quality MP4
        animator.save(
            PROJECT_ROOT
            / "results"
            / "rssi"
            / "ideal"
            / "animations"
            / "baseline_3d.mp4",
            fps=30,
            dpi=150,
        )

        # Display interactively
        animator.show()


if __name__ == "__main__":
    main()
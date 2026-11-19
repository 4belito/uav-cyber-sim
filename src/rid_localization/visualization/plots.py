from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

from rid_localization.core.simulation import SimulationResult


def plot_position_history(
    result: SimulationResult,
) -> None:
    """
    Plot x, y, and z position histories.

    One figure is created for each vehicle.
    """

    vehicle_data = {
        "Spoofer": result.spoofer_positions,
        **result.observer_positions,
    }

    for vehicle_id, positions in vehicle_data.items():

        fig, ax = plt.subplots(
            figsize=(9, 5)
        )

        ax.plot(
            result.time,
            positions[:, 0],
            label="x (East)",
        )

        ax.plot(
            result.time,
            positions[:, 1],
            label="y (North)",
        )

        ax.plot(
            result.time,
            positions[:, 2],
            label="z (Altitude)",
        )

        ax.set_title(
            f"Position History — {vehicle_id}"
        )

        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Position [m]")

        ax.grid(True)
        ax.legend()

        fig.tight_layout()


def plot_speed_history(
    result: SimulationResult,
) -> None:
    """
    Plot vehicle speed magnitude versus time.
    """

    vehicle_data = {
        "Spoofer": result.spoofer_velocities,
        **result.observer_velocities,
    }

    fig, ax = plt.subplots(
        figsize=(9, 5)
    )

    for vehicle_id, velocities in vehicle_data.items():

        speed = np.linalg.norm(
            velocities,
            axis=1,
        )

        ax.plot(
            result.time,
            speed,
            label=vehicle_id,
        )

    ax.set_title(
        "Vehicle Speed History"
    )

    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Speed [m/s]")

    ax.grid(True)
    ax.legend()

    fig.tight_layout()


def show_diagnostic_plots(
    result: SimulationResult,
) -> None:
    """
    Generate all baseline diagnostic plots.
    """

    plot_position_history(result)
    plot_speed_history(result)

    plt.show()
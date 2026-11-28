from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np


def plot_rssi_noise_rmse(
    condition_results,
) -> None:

    noise = np.asarray([
        result.noise_std_db
        for result in condition_results
    ])

    mean_rmse = np.asarray([
        np.mean(
            result.rmse_3d_m
        )
        for result in condition_results
    ])

    std_rmse = np.asarray([
        np.std(
            result.rmse_3d_m
        )
        for result in condition_results
    ])

    fig, ax = plt.subplots(
        figsize=(9, 5)
    )

    ax.errorbar(
        noise,
        mean_rmse,
        yerr=std_rmse,
        marker="o",
        capsize=4,
    )

    ax.set_title(
        "RSSI Noise vs 3-D Localization RMSE"
    )

    ax.set_xlabel(
        "RSSI Measurement Standard Deviation [dB]"
    )

    ax.set_ylabel(
        "3-D Position RMSE [m]"
    )

    ax.grid(True)

    fig.tight_layout()
    return fig


def plot_rssi_noise_components(
    condition_results,
) -> None:

    noise = np.asarray([
        result.noise_std_db
        for result in condition_results
    ])

    horizontal = np.asarray([
        np.mean(
            result.rmse_horizontal_m
        )
        for result in condition_results
    ])

    vertical = np.asarray([
        np.mean(
            result.rmse_vertical_m
        )
        for result in condition_results
    ])

    fig, ax = plt.subplots(
        figsize=(9, 5)
    )

    ax.plot(
        noise,
        horizontal,
        marker="o",
        label="Horizontal RMSE",
    )

    ax.plot(
        noise,
        vertical,
        marker="o",
        label="Vertical RMSE",
    )

    ax.set_title(
        "Horizontal vs Vertical RSSI Localization Error"
    )

    ax.set_xlabel(
        "RSSI Measurement Standard Deviation [dB]"
    )

    ax.set_ylabel(
        "RMSE [m]"
    )

    ax.grid(True)
    ax.legend()

    fig.tight_layout()
    return fig


def show_rssi_noise_experiment(
    condition_results,
) -> None:

    plot_rssi_noise_rmse(
        condition_results
    )

    plot_rssi_noise_components(
        condition_results
    )

    plt.show()
def plot_geometry_rmse(
    results,
):

    names = [
        result.name
        for result in results
    ]

    rmse = [
        np.mean(result.rmse_3d_m)
        for result in results
    ]

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.bar(
        names,
        rmse,
    )

    ax.set_title(
        "Effect of Observer Geometry on RSSI Localization"
    )

    ax.set_xlabel(
        "Observer Geometry"
    )

    ax.set_ylabel(
        "Mean 3-D RMSE [m]"
    )

    ax.grid(
        True,
        axis="y",
    )

    fig.tight_layout()

    return fig


def plot_geometry_components(
    results,
):

    names = [
        result.name
        for result in results
    ]

    horizontal = [
        np.mean(
            result.rmse_horizontal_m
        )
        for result in results
    ]

    vertical = [
        np.mean(
            result.rmse_vertical_m
        )
        for result in results
    ]

    x = np.arange(
        len(names)
    )

    width = 0.36

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.bar(
        x - width / 2,
        horizontal,
        width,
        label="Horizontal",
    )

    ax.bar(
        x + width / 2,
        vertical,
        width,
        label="Vertical",
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels(
        names
    )

    ax.set_title(
        "Horizontal and Vertical Error by Geometry"
    )

    ax.set_xlabel(
        "Observer Geometry"
    )

    ax.set_ylabel(
        "RMSE [m]"
    )

    ax.legend()

    ax.grid(
        True,
        axis="y",
    )

    fig.tight_layout()

    return fig

def plot_observer_count_rmse(
    results,
):

    counts = [
        result.num_observers
        for result in results
    ]

    rmse = [
        np.mean(
            result.rmse_3d_m
        )
        for result in results
    ]

    rmse_std = [
        np.std(
            result.rmse_3d_m
        )
        for result in results
    ]

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.errorbar(
        counts,
        rmse,
        yerr=rmse_std,
        marker="o",
        capsize=5,
    )

    ax.set_title(
        "Effect of Observer Count on RSSI Localization"
    )

    ax.set_xlabel(
        "Number of Observer UAVs"
    )

    ax.set_ylabel(
        "3-D RMSE [m]"
    )

    ax.set_xticks(
        counts
    )

    ax.grid(True)

    fig.tight_layout()

    return fig

def plot_geometry_configuration(
    simulation_result,
    geometry_name: str,
):
    """
    Plot the 3-D geometry used in one RSSI geometry experiment.

    Shows:
        - complete observer trajectories
        - observer initial positions
        - spoofer trajectory
        - spoofer initial position

    Parameters
    ----------
    simulation_result:
        SimulationResult generated from the geometry configuration.

    geometry_name:
        Human-readable geometry identifier.

    Returns
    -------
    matplotlib.figure.Figure
    """

    fig = plt.figure(
        figsize=(12.8, 7.2)
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    # ----------------------------------------------------------
    # Spoofer trajectory
    # ----------------------------------------------------------

    spoofer_positions = (
        simulation_result
        .spoofer_positions
    )

    ax.plot(
        spoofer_positions[:, 0],
        spoofer_positions[:, 1],
        spoofer_positions[:, 2],
        linewidth=2.5,
        label="Spoofer trajectory",
    )

    # Initial spoofer position
    ax.scatter(
        spoofer_positions[0, 0],
        spoofer_positions[0, 1],
        spoofer_positions[0, 2],
        marker="x",
        s=120,
        label="Spoofer start",
    )

    # Final spoofer position
    ax.scatter(
        spoofer_positions[-1, 0],
        spoofer_positions[-1, 1],
        spoofer_positions[-1, 2],
        marker="x",
        s=80,
    )

    # ----------------------------------------------------------
    # Observer trajectories
    # ----------------------------------------------------------

    for (
        observer_id,
        positions
    ) in (
        simulation_result
        .observer_positions
        .items()
    ):

        # Full trajectory
        line, = ax.plot(
            positions[:, 0],
            positions[:, 1],
            positions[:, 2],
            linewidth=1.8,
            label=observer_id,
        )

        # Use same line color for starting point.
        line_color = line.get_color()

        ax.scatter(
            positions[0, 0],
            positions[0, 1],
            positions[0, 2],
            marker="^",
            s=90,
            color=line_color,
        )

        # Label starting position.
        ax.text(
            positions[0, 0],
            positions[0, 1],
            positions[0, 2] + 5.0,
            observer_id,
            fontsize=11,
        )

    # ----------------------------------------------------------
    # Axis formatting
    # ----------------------------------------------------------

    ax.set_xlabel(
        "East x [m]"
    )

    ax.set_ylabel(
        "North y [m]"
    )

    ax.set_zlabel(
        "Altitude z [m]"
    )

    display_name = (
        geometry_name
        .replace("_", " ")
        .title()
    )

    ax.set_title(
        f"Observer Geometry: {display_name}"
    )

    # ----------------------------------------------------------
    # Equal-ish spatial scaling
    # ----------------------------------------------------------

    all_positions = [
        spoofer_positions
    ]

    all_positions.extend(
        simulation_result
        .observer_positions
        .values()
    )

    all_positions = np.vstack(
        all_positions
    )

    minimum = np.min(
        all_positions,
        axis=0,
    )

    maximum = np.max(
        all_positions,
        axis=0,
    )

    center = (
        minimum + maximum
    ) / 2.0

    span = np.max(
        maximum - minimum
    )

    if span < 1.0:
        span = 1.0

    half_span = (
        0.55 * span
    )

    ax.set_xlim(
        center[0] - half_span,
        center[0] + half_span,
    )

    ax.set_ylim(
        center[1] - half_span,
        center[1] + half_span,
    )

    ax.set_zlim(
        max(
            0.0,
            center[2] - half_span,
        ),
        center[2] + half_span,
    )

    ax.legend(
        loc="upper right",
        fontsize=11,
    )

    # Viewing angle chosen to make altitude
    # diversity visible.
    ax.view_init(
        elev=25,
        azim=-60,
    )

    fig.tight_layout()

    return fig

def plot_aoa_phase_noise_position_rmse(
    results,
):

    phase_noise = np.asarray([
        result.phase_noise_std_deg
        for result in results
    ])

    rmse = np.asarray([
        np.nanmean(
            result.rmse_3d_m
        )
        for result in results
    ])

    rmse_std = np.asarray([
        np.nanstd(
            result.rmse_3d_m
        )
        for result in results
    ])

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.errorbar(
        phase_noise,
        rmse,
        yerr=rmse_std,
        marker="o",
        capsize=5,
    )

    ax.set_title(
        "Phase Measurement Uncertainty vs AoA Localization Error"
    )

    ax.set_xlabel(
        "Per-Element Phase Noise Standard Deviation [deg]"
    )

    ax.set_ylabel(
        "3-D Position RMSE [m]"
    )

    ax.grid(True)

    fig.tight_layout()

    return fig


def plot_aoa_phase_noise_bearing_error(
    results,
):

    phase_noise = np.asarray([
        result.phase_noise_std_deg
        for result in results
    ])

    mean_error = np.asarray([
        np.nanmean(
            result.mean_bearing_error_deg
        )
        for result in results
    ])

    p95_error = np.asarray([
        np.nanmean(
            result.p95_bearing_error_deg
        )
        for result in results
    ])

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.plot(
        phase_noise,
        mean_error,
        marker="o",
        label="Mean bearing error",
    )

    ax.plot(
        phase_noise,
        p95_error,
        marker="o",
        label="P95 bearing error",
    )

    ax.set_title(
        "Phase Measurement Uncertainty vs Bearing Error"
    )

    ax.set_xlabel(
        "Per-Element Phase Noise Standard Deviation [deg]"
    )

    ax.set_ylabel(
        "Bearing Angular Error [deg]"
    )

    ax.grid(True)
    ax.legend()

    fig.tight_layout()

    return fig


def plot_aoa_phase_noise_components(
    results,
):

    phase_noise = np.asarray([
        result.phase_noise_std_deg
        for result in results
    ])

    horizontal = np.asarray([
        np.nanmean(
            result.rmse_horizontal_m
        )
        for result in results
    ])

    vertical = np.asarray([
        np.nanmean(
            result.rmse_vertical_m
        )
        for result in results
    ])

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.plot(
        phase_noise,
        horizontal,
        marker="o",
        label="Horizontal RMSE",
    )

    ax.plot(
        phase_noise,
        vertical,
        marker="o",
        label="Vertical RMSE",
    )

    ax.set_title(
        "Horizontal and Vertical AoA Localization Error"
    )

    ax.set_xlabel(
        "Per-Element Phase Noise Standard Deviation [deg]"
    )

    ax.set_ylabel(
        "RMSE [m]"
    )

    ax.grid(True)
    ax.legend()

    fig.tight_layout()

    return fig
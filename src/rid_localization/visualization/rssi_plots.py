from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np


def plot_rssi_vs_distance(
    distances_m: np.ndarray,
    rssi_dbm: np.ndarray,
):

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    ax.semilogx(
        distances_m,
        rssi_dbm,
        marker="o",
        linewidth=2.2,
    )

    ax.set_title(
        "RSSI vs Transmitter-Receiver Distance"
    )

    ax.set_xlabel(
        "Distance [m]"
    )

    ax.set_ylabel(
        "RSSI [dBm]"
    )

    ax.grid(
        True,
        which="both",
    )

    fig.tight_layout()

    return fig


def plot_distance_history(
    time: np.ndarray,
    distances: dict[str, np.ndarray],
):

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    for observer_id, distance in distances.items():

        ax.plot(
            time,
            distance,
            label=observer_id,
            linewidth=2.2,
        )

    ax.set_title(
        "Observer-to-Spoofer Distance"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "3-D Distance [m]"
    )

    ax.grid(True)

    ax.legend()

    fig.tight_layout()

    return fig


def plot_rssi_history(
    time: np.ndarray,
    rssi_dbm: dict[str, np.ndarray],
):

    fig, ax = plt.subplots(
        figsize=(12.8, 7.2)
    )

    for observer_id, rssi in rssi_dbm.items():

        ax.plot(
            time,
            rssi,
            label=observer_id,
            linewidth=2.2,
        )

    ax.set_title(
        "RSSI History"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "RSSI [dBm]"
    )

    ax.grid(True)

    ax.legend()

    fig.tight_layout()

    return fig
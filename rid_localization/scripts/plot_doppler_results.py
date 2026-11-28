from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


# ==============================================================
# Paths
# ==============================================================

PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
)


# ==============================================================
# Figure configuration
#
# Designed for FOUR figures arranged 2x2 on a 16:9 PowerPoint
# slide.
# ==============================================================

FIGURE_SIZE = (
    5.8,
    4.0,
)

SAVE_DPI = 300


# ==============================================================
# CSV loading
# ==============================================================

def load_csv(
    path: Path,
):

    if not path.exists():
        raise FileNotFoundError(
            f"CSV file does not exist: {path}"
        )

    with path.open(
        "r",
        encoding="utf-8",
        newline="",
    ) as file:

        rows = list(
            csv.DictReader(
                file
            )
        )

    if not rows:
        raise ValueError(
            f"CSV file is empty: {path}"
        )

    data = {}

    for key in rows[0]:

        values = [
            row[key]
            for row in rows
        ]

        try:

            data[key] = np.asarray(
                values,
                dtype=float,
            )

        except ValueError:

            data[key] = np.asarray(
                values,
                dtype=object,
            )

    return data


# ==============================================================
# Figure saving
# ==============================================================

def save(
    fig,
    directory,
    name,
):

    directory.mkdir(
        parents=True,
        exist_ok=True,
    )

    png_path = (
        directory
        / f"{name}.png"
    )

    pdf_path = (
        directory
        / f"{name}.pdf"
    )

    fig.savefig(
        png_path,
        dpi=SAVE_DPI,
        bbox_inches="tight",
        pad_inches=0.05,
    )

    fig.savefig(
        pdf_path,
        bbox_inches="tight",
        pad_inches=0.05,
    )

    print(
        f"Saved: {png_path}"
    )

    print(
        f"Saved: {pdf_path}"
    )

    plt.close(
        fig
    )


# ==============================================================
# Presentation style
# ==============================================================

def configure_style():
    """
    Configure Matplotlib for figures intended to occupy
    approximately one quadrant of a PowerPoint slide.
    """

    plt.rcParams.update({

        "figure.figsize":
            FIGURE_SIZE,

        "font.size":
            10,

        "axes.titlesize":
            12,

        "axes.labelsize":
            10,

        "xtick.labelsize":
            9,

        "ytick.labelsize":
            9,

        "legend.fontsize":
            8.5,

        "lines.linewidth":
            1.8,

        "lines.markersize":
            5.5,

        "axes.grid":
            True,

        "figure.dpi":
            120,

        "savefig.dpi":
            SAVE_DPI,

        "savefig.bbox":
            "tight",

        "savefig.pad_inches":
            0.05,
    })


# ==============================================================
# D2 — Doppler measurement noise
# ==============================================================

def plot_noise():

    path = (
        RESULTS_ROOT
        / "noise"
        / "data"
        / "doppler_noise_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping Doppler-noise plot: "
            f"{path} not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "noise"
        / "figures"
    )

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        data[
            "noise_std_hz"
        ],
        data[
            "position_rmse_m_mean"
        ],
        marker="o",
    )

    ax.set_title(
        "Doppler Noise vs Localization Error"
    )

    ax.set_xlabel(
        "Frequency noise σ [Hz]"
    )

    ax.set_ylabel(
        "3-D position RMSE [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    fig.tight_layout(
        pad=0.8
    )

    save(
        fig,
        out,
        "doppler_noise_vs_position_rmse",
    )


# ==============================================================
# D3 — Observer geometry
# ==============================================================

def plot_geometry():

    path = (
        RESULTS_ROOT
        / "geometry"
        / "data"
        / "doppler_geometry_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping geometry plot: "
            f"{path} not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "geometry"
        / "figures"
    )

    display_names = {
        "good":
            "Good",

        "same_side":
            "Same Side",

        "clustered":
            "Clustered",

        "linear_baseline":
            "Linear",
    }

    labels = [
        display_names.get(
            str(value),
            str(value)
            .replace(
                "_",
                " ",
            )
            .title(),
        )
        for value
        in data[
            "geometry"
        ]
    ]

    x = np.arange(
        len(
            labels
        )
    )

    rmse = data[
        "position_rmse_m_mean"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    bars = ax.bar(
        x,
        rmse,
        width=0.65,
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels(
        labels
    )

    ax.set_title(
        "Observer Geometry vs Doppler Error"
    )

    ax.set_xlabel(
        "Observer geometry"
    )

    ax.set_ylabel(
        "3-D position RMSE [m]"
    )

    ax.grid(
        True,
        axis="y",
        alpha=0.3,
    )

    # Add numerical values above bars.
    for bar, value in zip(
        bars,
        rmse,
    ):

        ax.text(
            (
                bar.get_x()
                + bar.get_width()
                / 2.0
            ),
            bar.get_height(),
            f"{value:.1f}",
            ha="center",
            va="bottom",
            fontsize=8.5,
        )

    fig.tight_layout(
        pad=0.8
    )

    save(
        fig,
        out,
        "geometry_vs_position_rmse",
    )


# ==============================================================
# D4 — Observer count
# ==============================================================

def plot_observer_count():

    path = (
        RESULTS_ROOT
        / "observer_count"
        / "data"
        / "doppler_observer_count_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping observer-count plot: "
            f"{path} not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "observer_count"
        / "figures"
    )

    observers = data[
        "num_observers"
    ]

    rmse = data[
        "position_rmse_m_mean"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        observers,
        rmse,
        marker="o",
        label="3-D RMSE",
    )

    # Show Monte Carlo spread when available.
    if (
        "position_rmse_m_std"
        in data
    ):

        rmse_std = data[
            "position_rmse_m_std"
        ]

        ax.fill_between(
            observers,
            rmse - rmse_std,
            rmse + rmse_std,
            alpha=0.15,
            label="±1 SD",
        )

    ax.set_title(
        "Observer Count vs Doppler Accuracy"
    )

    ax.set_xlabel(
        "Number of observer UAVs"
    )

    ax.set_ylabel(
        "3-D position RMSE [m]"
    )

    ax.set_xticks(
        observers
    )

    if (
        "position_rmse_m_std"
        in data
    ):

        ax.legend(
            frameon=False,
        )

    ax.grid(
        True,
        alpha=0.3,
    )

    fig.tight_layout(
        pad=0.8
    )

    save(
        fig,
        out,
        "observer_count_vs_position_rmse",
    )


# ==============================================================
# D5 — Observer mobility
# ==============================================================

def plot_mobility():

    path = (
        RESULTS_ROOT
        / "mobility"
        / "data"
        / "doppler_mobility_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping mobility plot: "
            f"{path} not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "mobility"
        / "figures"
    )

    speed = data[
        "observer_speed_mps"
    ]

    rmse = data[
        "position_rmse_m_mean"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        speed,
        rmse,
        marker="o",
    )

    ax.set_title(
        "Observer Motion vs Doppler Accuracy"
    )

    ax.set_xlabel(
        "Observer UAV speed [m/s]"
    )

    ax.set_ylabel(
        "3-D position RMSE [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    fig.tight_layout(
        pad=0.8
    )

    save(
        fig,
        out,
        "observer_speed_vs_position_rmse",
    )


# ==============================================================
# D6 — Carrier-frequency offset
# ==============================================================

def plot_frequency_bias():

    path = (
        RESULTS_ROOT
        / "frequency_bias"
        / "data"
        / "doppler_frequency_bias_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping frequency-bias plot: "
            f"{path} not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "frequency_bias"
        / "figures"
    )

    bias = data[
        "frequency_bias_hz"
    ]

    rmse = data[
        "position_rmse_m_mean"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        bias,
        rmse,
        marker="o",
    )

    ax.set_title(
        "Frequency Bias vs Doppler Error"
    )

    ax.set_xlabel(
        "Uncompensated frequency bias [Hz]"
    )

    ax.set_ylabel(
        "3-D position RMSE [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    fig.tight_layout(
        pad=0.8
    )

    save(
        fig,
        out,
        "frequency_bias_vs_position_rmse",
    )


# ==============================================================
# Main
# ==============================================================

def main():

    configure_style()

    print()
    print("=" * 76)
    print(
        "GENERATING DOPPLER POWERPOINT FIGURES"
    )
    print("=" * 76)

    print()
    print(
        "D2 — Frequency-measurement uncertainty"
    )

    plot_noise()

    print()
    print(
        "D3 — Observer geometry"
    )

    plot_geometry()

    print()
    print(
        "D4 — Observer count"
    )

    plot_observer_count()

    print()
    print(
        "D5 — Observer mobility"
    )

    plot_mobility()

    print()
    print(
        "D6 — Frequency bias"
    )

    plot_frequency_bias()

    print()
    print("=" * 76)
    print(
        "Doppler figure generation complete."
    )
    print("=" * 76)


if __name__ == "__main__":
    main()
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
    / "rssi"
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
) -> dict[str, np.ndarray]:
    """
    Load a CSV file.

    Numeric columns are converted to float NumPy arrays.
    Non-numeric columns remain object arrays.
    """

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
            csv.DictReader(file)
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
# Presentation style
# ==============================================================

def configure_style():
    """
    Configure Matplotlib for quadrant-sized PowerPoint figures.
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
# Save helper
# ==============================================================

def save_figure(
    fig,
    output_dir: Path,
    filename: str,
):

    output_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    png_path = (
        output_dir
        / f"{filename}.png"
    )

    pdf_path = (
        output_dir
        / f"{filename}.pdf"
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
# Utility
# ==============================================================

def first_existing_path(
    candidates,
):

    for path in candidates:

        if path.exists():
            return path

    return None


# ==============================================================
# R1 — Ideal localization
# ==============================================================

def plot_ideal_results():

    path = first_existing_path([
        RESULTS_ROOT
        / "ideal"
        / "data"
        / "ideal_localization_summary.csv",

        RESULTS_ROOT
        / "ideal"
        / "data"
        / "rssi_ideal_summary.csv",
    ])

    if path is None:

        print(
            "Skipping ideal RSSI plots: "
            "ideal summary CSV not found."
        )

        return

    data = load_csv(
        path
    )

    out = (
        RESULTS_ROOT
        / "ideal"
        / "figures"
    )

    if (
        "num_observers" not in data
    ):

        print(
            "Skipping ideal RSSI plot: "
            "'num_observers' column not found."
        )

        return

    observers = data[
        "num_observers"
    ]

    # ----------------------------------------------------------
    # Ideal localization error
    # ----------------------------------------------------------

    if (
        "rmse_3d_m"
        in data
    ):

        rmse = data[
            "rmse_3d_m"
        ]

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        x = np.arange(
            len(observers)
        )

        bars = ax.bar(
            x,
            rmse,
            width=0.6,
        )

        ax.set_xticks(
            x
        )

        ax.set_xticklabels([
            str(int(n))
            for n in observers
        ])

        ax.set_title(
            "Ideal RSSI Localization"
        )

        ax.set_xlabel(
            "Number of observer UAVs"
        )

        ax.set_ylabel(
            "3-D RMSE [m]"
        )

        ax.grid(
            True,
            axis="y",
            alpha=0.3,
        )

        for bar, value in zip(
            bars,
            rmse,
        ):

            if np.isfinite(value):

                label = (
                    "≈0"
                    if abs(value) < 1e-6
                    else f"{value:.2f}"
                )

                ax.text(
                    (
                        bar.get_x()
                        + bar.get_width()
                        / 2.0
                    ),
                    bar.get_height(),
                    label,
                    ha="center",
                    va="bottom",
                    fontsize=8.5,
                )

        fig.tight_layout(
            pad=0.8
        )

        save_figure(
            fig,
            out,
            "ideal_rssi_localization",
        )

    # ----------------------------------------------------------
    # Ideal availability
    # ----------------------------------------------------------

    if (
        "availability"
        in data
    ):

        availability = (
            100.0
            * data[
                "availability"
            ]
        )

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        x = np.arange(
            len(observers)
        )

        bars = ax.bar(
            x,
            availability,
            width=0.6,
        )

        ax.set_xticks(
            x
        )

        ax.set_xticklabels([
            str(int(n))
            for n in observers
        ])

        ax.set_ylim(
            0,
            110,
        )

        ax.set_title(
            "Ideal RSSI Observability"
        )

        ax.set_xlabel(
            "Number of observer UAVs"
        )

        ax.set_ylabel(
            "Valid solutions [%]"
        )

        ax.grid(
            True,
            axis="y",
            alpha=0.3,
        )

        for bar, value in zip(
            bars,
            availability,
        ):

            ax.text(
                (
                    bar.get_x()
                    + bar.get_width()
                    / 2.0
                ),
                value + 2.0,
                f"{value:.0f}%",
                ha="center",
                va="bottom",
                fontsize=8.5,
            )

        fig.tight_layout(
            pad=0.8
        )

        save_figure(
            fig,
            out,
            "ideal_rssi_availability",
        )


# ==============================================================
# R2 — RSSI noise sensitivity
# ==============================================================

def plot_noise_results():

    path = first_existing_path([
        RESULTS_ROOT
        / "noise"
        / "data"
        / "rssi_noise_summary.csv",

        RESULTS_ROOT
        / "noise"
        / "data"
        / "noise_summary.csv",
    ])

    if path is None:

        print(
            "Skipping RSSI-noise plots: "
            "noise summary CSV not found."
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

    if (
        "noise_std_db"
        not in data
    ):

        print(
            "Skipping RSSI-noise plot: "
            "'noise_std_db' column not found."
        )

        return

    noise = data[
        "noise_std_db"
    ]

    # ----------------------------------------------------------
    # Noise -> 3-D RMSE
    # ----------------------------------------------------------

    rmse_column = None

    for candidate in [
        "rmse_3d_mean_m",
        "rmse_3d_m",
    ]:

        if candidate in data:

            rmse_column = candidate
            break

    if rmse_column is not None:

        rmse = data[
            rmse_column
        ]

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        ax.plot(
            noise,
            rmse,
            marker="o",
            label="3-D RMSE",
        )

        if (
            "rmse_3d_std_m"
            in data
        ):

            std = data[
                "rmse_3d_std_m"
            ]

            ax.fill_between(
                noise,
                rmse - std,
                rmse + std,
                alpha=0.15,
                label="±1 SD",
            )

        ax.set_title(
            "RSSI Noise vs Localization Error"
        )

        ax.set_xlabel(
            "RSSI noise σ [dB]"
        )

        ax.set_ylabel(
            "3-D RMSE [m]"
        )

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

        save_figure(
            fig,
            out,
            "rssi_noise_vs_3d_rmse",
        )

    # ----------------------------------------------------------
    # Horizontal vs vertical
    # ----------------------------------------------------------

    horizontal_column = None
    vertical_column = None

    for candidate in [
        "rmse_horizontal_mean_m",
        "rmse_horizontal_m",
    ]:

        if candidate in data:

            horizontal_column = candidate
            break

    for candidate in [
        "rmse_vertical_mean_m",
        "rmse_vertical_m",
    ]:

        if candidate in data:

            vertical_column = candidate
            break

    if (
        horizontal_column is not None
        and vertical_column is not None
    ):

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        ax.plot(
            noise,
            data[
                horizontal_column
            ],
            marker="o",
            label="Horizontal",
        )

        ax.plot(
            noise,
            data[
                vertical_column
            ],
            marker="s",
            label="Vertical",
        )

        ax.set_title(
            "RSSI Noise: Horizontal vs Vertical"
        )

        ax.set_xlabel(
            "RSSI noise σ [dB]"
        )

        ax.set_ylabel(
            "RMSE [m]"
        )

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

        save_figure(
            fig,
            out,
            "rssi_noise_horizontal_vertical",
        )


# ==============================================================
# R3 — Observer geometry
# ==============================================================

def plot_geometry_results():

    path = first_existing_path([
        RESULTS_ROOT
        / "geometry"
        / "data"
        / "geometry_summary.csv",

        RESULTS_ROOT
        / "geometry"
        / "data"
        / "rssi_geometry_summary.csv",
    ])

    if path is None:

        print(
            "Skipping RSSI geometry plots: "
            "geometry summary CSV not found."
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

    if (
        "geometry"
        not in data
    ):

        print(
            "Skipping geometry plot: "
            "'geometry' column not found."
        )

        return

    display_names = {
        "good_3d":
            "Good 3-D",

        "good":
            "Good",

        "same_altitude":
            "Same Alt.",

        "same_side":
            "Same Side",

        "clustered":
            "Clustered",

        "near_collinear":
            "Linear",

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

    rmse_column = None

    for candidate in [
        "rmse_3d_mean_m",
        "rmse_3d_m",
    ]:

        if candidate in data:

            rmse_column = candidate
            break

    if rmse_column is None:
        return

    rmse = data[
        rmse_column
    ]

    x = np.arange(
        len(labels)
    )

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
        "Observer Geometry vs RSSI Error"
    )

    ax.set_xlabel(
        "Observer geometry"
    )

    ax.set_ylabel(
        "3-D RMSE [m]"
    )

    ax.grid(
        True,
        axis="y",
        alpha=0.3,
    )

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

    save_figure(
        fig,
        out,
        "geometry_vs_3d_rmse",
    )

    # ----------------------------------------------------------
    # Geometry conditioning
    # ----------------------------------------------------------

    condition_column = None

    for candidate in [
        "median_condition_number_mean",
        "condition_number_median_mean",
        "median_condition_number",
    ]:

        if candidate in data:

            condition_column = candidate
            break

    if condition_column is not None:

        condition = data[
            condition_column
        ]

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        ax.scatter(
            condition,
            rmse,
            s=55,
        )

        for (
            condition_value,
            rmse_value,
            label,
        ) in zip(
            condition,
            rmse,
            labels,
        ):

            ax.annotate(
                label,
                (
                    condition_value,
                    rmse_value,
                ),
                xytext=(
                    5,
                    4,
                ),
                textcoords=(
                    "offset points"
                ),
                fontsize=8,
            )

        ax.set_title(
            "RSSI Geometry Conditioning vs Error"
        )

        ax.set_xlabel(
            "Median condition number"
        )

        ax.set_ylabel(
            "3-D RMSE [m]"
        )

        ax.grid(
            True,
            alpha=0.3,
        )

        fig.tight_layout(
            pad=0.8
        )

        save_figure(
            fig,
            out,
            "condition_number_vs_rmse",
        )


# ==============================================================
# R4 — Observer count
# ==============================================================

def plot_observer_count_results():

    path = (
        RESULTS_ROOT
        / "observer_count"
        / "data"
        / "observer_count_summary.csv"
    )

    if not path.exists():

        print(
            f"Skipping RSSI observer-count plots: "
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

    # ----------------------------------------------------------
    # Observer count -> error
    # ----------------------------------------------------------

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    if (
        "rmse_3d_mean_m"
        in data
    ):

        ax.plot(
            observers,
            data[
                "rmse_3d_mean_m"
            ],
            marker="o",
            label="3-D RMSE",
        )

    if (
        "median_error_mean_m"
        in data
    ):

        ax.plot(
            observers,
            data[
                "median_error_mean_m"
            ],
            marker="s",
            label="Median",
        )

    if (
        "p95_error_mean_m"
        in data
    ):

        ax.plot(
            observers,
            data[
                "p95_error_mean_m"
            ],
            marker="^",
            label="P95",
        )

    ax.set_title(
        "Observer Count vs RSSI Error"
    )

    ax.set_xlabel(
        "Number of observer UAVs"
    )

    ax.set_ylabel(
        "Localization error [m]"
    )

    ax.set_xticks(
        observers
    )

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

    save_figure(
        fig,
        out,
        "observer_count_vs_error",
    )

    # ----------------------------------------------------------
    # Observer count -> geometry conditioning
    # ----------------------------------------------------------

    if (
        "condition_number_median_mean"
        in data
    ):

        fig, ax = plt.subplots(
            figsize=FIGURE_SIZE
        )

        ax.plot(
            observers,
            data[
                "condition_number_median_mean"
            ],
            marker="o",
            label="Median κ",
        )

        if (
            "condition_number_p95_mean"
            in data
        ):

            ax.plot(
                observers,
                data[
                    "condition_number_p95_mean"
                ],
                marker="s",
                label="P95 κ",
            )

        ax.set_title(
            "Observer Count vs RSSI Conditioning"
        )

        ax.set_xlabel(
            "Number of observer UAVs"
        )

        ax.set_ylabel(
            "Condition number"
        )

        ax.set_xticks(
            observers
        )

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

        save_figure(
            fig,
            out,
            "observer_count_vs_condition_number",
        )


# ==============================================================
# Optional — Observer mobility
#
# This automatically plots the result if/when we create the
# RSSI observer-motion experiment.
# ==============================================================

def plot_mobility_results():

    path = first_existing_path([
        RESULTS_ROOT
        / "mobility"
        / "data"
        / "rssi_mobility_summary.csv",

        RESULTS_ROOT
        / "mobility"
        / "data"
        / "mobility_summary.csv",
    ])

    if path is None:

        print(
            "Skipping RSSI mobility plot: "
            "no mobility CSV yet."
        )

        return

    data = load_csv(
        path
    )

    if (
        "observer_speed_mps"
        not in data
    ):

        return

    out = (
        RESULTS_ROOT
        / "mobility"
        / "figures"
    )

    rmse_column = None

    for candidate in [
        "rmse_3d_mean_m",
        "position_rmse_m_mean",
    ]:

        if candidate in data:

            rmse_column = candidate
            break

    if rmse_column is None:
        return

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        data[
            "observer_speed_mps"
        ],
        data[
            rmse_column
        ],
        marker="o",
    )

    ax.set_title(
        "Observer Motion vs RSSI Accuracy"
    )

    ax.set_xlabel(
        "Observer UAV speed [m/s]"
    )

    ax.set_ylabel(
        "3-D RMSE [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    fig.tight_layout(
        pad=0.8
    )

    save_figure(
        fig,
        out,
        "observer_speed_vs_3d_rmse",
    )


# ==============================================================
# Main
# ==============================================================

def main():

    configure_style()

    print()
    print("=" * 76)
    print(
        "GENERATING RSSI POWERPOINT FIGURES"
    )
    print("=" * 76)

    print()
    print(
        "R1 — Ideal localization"
    )

    plot_ideal_results()

    print()
    print(
        "R2 — RSSI measurement uncertainty"
    )

    plot_noise_results()

    print()
    print(
        "R3 — Observer geometry"
    )

    plot_geometry_results()

    print()
    print(
        "R4 — Observer count"
    )

    plot_observer_count_results()

    print()
    print(
        "R5 — Observer mobility"
    )

    plot_mobility_results()

    print()
    print("=" * 76)
    print(
        "RSSI figure generation complete."
    )
    print("=" * 76)


if __name__ == "__main__":
    main()
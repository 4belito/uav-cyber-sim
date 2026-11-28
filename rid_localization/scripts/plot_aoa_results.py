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
    / "aoa"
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

    if not path.exists():
        raise FileNotFoundError(
            f"CSV file does not exist: {path}"
        )

    with path.open(
        "r",
        encoding="utf-8",
        newline="",
    ) as file:

        reader = csv.DictReader(
            file
        )

        rows = list(
            reader
        )

    if not rows:
        raise ValueError(
            f"CSV file is empty: {path}"
        )

    columns = {}

    for column_name in rows[0]:

        values = [
            row[column_name]
            for row in rows
        ]

        try:

            columns[
                column_name
            ] = np.asarray(
                values,
                dtype=float,
            )

        except ValueError:

            columns[
                column_name
            ] = np.asarray(
                values,
                dtype=object,
            )

    return columns


# ==============================================================
# Presentation style
# ==============================================================

def apply_plot_style() -> None:
    """
    Configure Matplotlib for figures intended to occupy
    approximately one quadrant of a 16:9 PowerPoint slide.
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
# Figure saving
# ==============================================================

def save_figure(
    fig,
    output_dir: Path,
    filename: str,
) -> None:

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


# ==============================================================
# A3 — Phase-noise sensitivity
# ==============================================================

def plot_phase_noise_results() -> None:

    csv_path = (
        RESULTS_ROOT
        / "noise"
        / "data"
        / "aoa_phase_noise_summary.csv"
    )

    if not csv_path.exists():

        print(
            f"Skipping phase-noise plots: "
            f"{csv_path} not found."
        )

        return

    data = load_csv(
        csv_path
    )

    output_dir = (
        RESULTS_ROOT
        / "noise"
        / "figures"
    )

    # ----------------------------------------------------------
    # Phase noise -> bearing error
    # ----------------------------------------------------------

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        data[
            "phase_noise_std_deg"
        ],
        data[
            "bearing_error_mean_deg"
        ],
        marker="o",
        label="Mean",
    )

    ax.plot(
        data[
            "phase_noise_std_deg"
        ],
        data[
            "bearing_error_p95_mean_deg"
        ],
        marker="s",
        label="P95",
    )

    ax.set_title(
        "Phase Noise vs Bearing Error"
    )

    ax.set_xlabel(
        "Phase noise σ [deg]"
    )

    ax.set_ylabel(
        "Bearing error [deg]"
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
        output_dir,
        "phase_noise_vs_bearing_error",
    )

    plt.close(
        fig
    )

    # ----------------------------------------------------------
    # Phase noise -> position RMSE
    # ----------------------------------------------------------

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    phase_noise = data[
        "phase_noise_std_deg"
    ]

    rmse = data[
        "rmse_3d_mean_m"
    ]

    ax.plot(
        phase_noise,
        rmse,
        marker="o",
        label="3-D RMSE",
    )

    if (
        "rmse_3d_std_m"
        in data
    ):

        rmse_std = data[
            "rmse_3d_std_m"
        ]

        lower = (
            rmse
            - rmse_std
        )

        upper = (
            rmse
            + rmse_std
        )

        ax.fill_between(
            phase_noise,
            lower,
            upper,
            alpha=0.2,
            label="±1 SD",
        )

    ax.set_title(
        "Phase Noise vs Localization Error"
    )

    ax.set_xlabel(
        "Phase noise σ [deg]"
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
        output_dir,
        "phase_noise_vs_3d_rmse",
    )

    plt.close(
        fig
    )


# ==============================================================
# A4 — Observer geometry
# ==============================================================

def plot_geometry_results() -> None:

    csv_path = (
        RESULTS_ROOT
        / "geometry"
        / "data"
        / "geometry_summary.csv"
    )

    if not csv_path.exists():

        print(
            f"Skipping geometry plots: "
            f"{csv_path} not found."
        )

        return

    data = load_csv(
        csv_path
    )

    output_dir = (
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

        "near_collinear":
            "Linear",
    }

    labels = [
        display_names.get(
            str(name),
            str(name)
            .replace(
                "_",
                " ",
            )
            .title(),
        )
        for name
        in data[
            "geometry"
        ]
    ]

    # ----------------------------------------------------------
    # Geometry -> RMSE
    # ----------------------------------------------------------

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    x = np.arange(
        len(
            data[
                "geometry"
            ]
        )
    )

    rmse = data[
        "rmse_3d_mean_m"
    ]

    bars = ax.bar(
        x,
        rmse,
        width=0.65,
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels(
        labels,
        rotation=0,
    )

    ax.set_title(
        "Observer Geometry vs AoA Error"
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
        output_dir,
        "geometry_vs_3d_rmse",
    )

    plt.close(
        fig
    )

    # ----------------------------------------------------------
    # Condition number -> RMSE
    # ----------------------------------------------------------

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    condition = data[
        "median_condition_number_mean"
    ]

    rmse = data[
        "rmse_3d_mean_m"
    ]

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
        "Geometry Conditioning vs Error"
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
        output_dir,
        "condition_number_vs_rmse",
    )

    plt.close(
        fig
    )


# ==============================================================
# A5 — Array configuration
# ==============================================================

def plot_array_results() -> None:

    csv_path = (
        RESULTS_ROOT
        / "array"
        / "data"
        / "array_summary.csv"
    )

    if not csv_path.exists():

        print(
            f"Skipping array plot: "
            f"{csv_path} not found."
        )

        return

    data = load_csv(
        csv_path
    )

    output_dir = (
        RESULTS_ROOT
        / "array"
        / "figures"
    )

    array_labels = [
        (
            f"{int(row)}×"
            f"{int(column)}"
        )
        for (
            row,
            column,
        )
        in zip(
            data[
                "rows"
            ],
            data[
                "columns"
            ],
        )
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    x = np.arange(
        len(
            data[
                "rows"
            ]
        )
    )

    rmse = data[
        "rmse_3d_mean_m"
    ]

    bars = ax.bar(
        x,
        rmse,
        width=0.6,
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels(
        array_labels
    )

    ax.set_title(
        "Array Size vs AoA Accuracy"
    )

    ax.set_xlabel(
        "Array configuration"
    )

    ax.set_ylabel(
        "3-D RMSE [m]"
    )

    ax.grid(
        True,
        axis="y",
        alpha=0.3,
    )

    for (
        bar,
        rmse_value,
        elements,
        aperture,
    ) in zip(
        bars,
        rmse,
        data[
            "num_elements"
        ],
        data[
            "aperture_x_m"
        ],
    ):

        label = (
            f"{rmse_value:.2f} m\n"
            f"{int(elements)} elem.\n"
            f"{100.0 * aperture:.1f} cm"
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
            fontsize=8,
        )

    fig.tight_layout(
        pad=0.8
    )

    save_figure(
        fig,
        output_dir,
        "array_size_vs_rmse",
    )

    plt.close(
        fig
    )


# ==============================================================
# A6 — Attitude uncertainty
# ==============================================================

def plot_attitude_results() -> None:

    csv_path = (
        RESULTS_ROOT
        / "attitude"
        / "data"
        / "attitude_summary.csv"
    )

    if not csv_path.exists():

        print(
            f"Skipping attitude plot: "
            f"{csv_path} not found."
        )

        return

    data = load_csv(
        csv_path
    )

    output_dir = (
        RESULTS_ROOT
        / "attitude"
        / "figures"
    )

    attitude_noise = data[
        "attitude_noise_std_deg"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        attitude_noise,
        data[
            "rmse_3d_mean_m"
        ],
        marker="o",
        label="3-D",
    )

    ax.plot(
        attitude_noise,
        data[
            "rmse_horizontal_mean_m"
        ],
        marker="s",
        label="Horizontal",
    )

    ax.plot(
        attitude_noise,
        data[
            "rmse_vertical_mean_m"
        ],
        marker="^",
        label="Vertical",
    )

    ax.set_title(
        "Attitude Uncertainty vs AoA Error"
    )

    ax.set_xlabel(
        "Attitude error σ [deg]"
    )

    ax.set_ylabel(
        "Position RMSE [m]"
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
        output_dir,
        "attitude_error_vs_rmse",
    )

    plt.close(
        fig
    )


# ==============================================================
# A7 — Observer count
# ==============================================================

def plot_observer_count_results() -> None:

    csv_path = (
        RESULTS_ROOT
        / "observer_count"
        / "data"
        / "observer_count_summary.csv"
    )

    if not csv_path.exists():

        print(
            f"Skipping observer-count plot: "
            f"{csv_path} not found."
        )

        return

    data = load_csv(
        csv_path
    )

    output_dir = (
        RESULTS_ROOT
        / "observer_count"
        / "figures"
    )

    observers = data[
        "num_observers"
    ]

    rmse = data[
        "rmse_3d_mean_m"
    ]

    fig, ax = plt.subplots(
        figsize=FIGURE_SIZE
    )

    ax.plot(
        observers,
        rmse,
        marker="o",
        label="3-D",
    )

    ax.plot(
        observers,
        data[
            "rmse_horizontal_mean_m"
        ],
        marker="s",
        label="Horizontal",
    )

    ax.plot(
        observers,
        data[
            "rmse_vertical_mean_m"
        ],
        marker="^",
        label="Vertical",
    )

    if (
        "rmse_3d_std_m"
        in data
    ):

        rmse_std = data[
            "rmse_3d_std_m"
        ]

        ax.fill_between(
            observers,
            rmse - rmse_std,
            rmse + rmse_std,
            alpha=0.15,
            label="3-D ±1 SD",
        )

    ax.set_title(
        "Observer Count vs AoA Accuracy"
    )

    ax.set_xlabel(
        "Number of observer UAVs"
    )

    ax.set_ylabel(
        "Position RMSE [m]"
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
        output_dir,
        "observer_count_vs_rmse",
    )

    plt.close(
        fig
    )


# ==============================================================
# Main
# ==============================================================

def main():

    apply_plot_style()

    print()
    print("=" * 76)
    print(
        "GENERATING AoA POWERPOINT FIGURES"
    )
    print("=" * 76)

    print()
    print(
        "A3 — Phase-noise sensitivity"
    )

    plot_phase_noise_results()

    print()
    print(
        "A4 — Observer geometry"
    )

    plot_geometry_results()

    print()
    print(
        "A5 — Array configuration"
    )

    plot_array_results()

    print()
    print(
        "A6 — Attitude uncertainty"
    )

    plot_attitude_results()

    print()
    print(
        "A7 — Observer count"
    )

    plot_observer_count_results()

    print()
    print("=" * 76)
    print(
        "AoA figure generation complete."
    )
    print("=" * 76)


if __name__ == "__main__":
    main()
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

CSV_PATH = (
    PROJECT_ROOT
    / "results"
    / "rssi"
    / "ideal"
    / "data"
    / "ideal_localization_summary.csv"
)

OUTPUT_DIR = (
    PROJECT_ROOT
    / "results"
    / "rssi"
    / "ideal"
    / "figures"
)


# ==============================================================
# CSV loader
# ==============================================================

def load_csv(
    path: Path,
) -> dict[str, np.ndarray]:

    if not path.exists():
        raise FileNotFoundError(
            f"Could not find: {path}"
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
            f"CSV is empty: {path}"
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

    plt.rcParams.update({

        "figure.figsize": (
            12.8,
            7.2,
        ),

        "font.size": 16,

        "axes.titlesize": 21,

        "axes.labelsize": 17,

        "xtick.labelsize": 15,

        "ytick.labelsize": 15,

        "legend.fontsize": 14,

        "figure.dpi": 120,

        "savefig.dpi": 300,

        "savefig.bbox": "tight",
    })


# ==============================================================
# Save helper
# ==============================================================

def save_figure(
    fig,
    filename: str,
):

    OUTPUT_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    png_path = (
        OUTPUT_DIR
        / f"{filename}.png"
    )

    pdf_path = (
        OUTPUT_DIR
        / f"{filename}.pdf"
    )

    fig.savefig(
        png_path,
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        pdf_path,
        bbox_inches="tight",
    )

    print(
        f"Saved: {png_path}"
    )

    print(
        f"Saved: {pdf_path}"
    )


# ==============================================================
# Ideal localization accuracy
# ==============================================================

def plot_ideal_accuracy(
    data,
):

    observers = data[
        "num_observers"
    ]

    rmse_3d = data[
        "rmse_3d_m"
    ]

    horizontal = data[
        "rmse_horizontal_m"
    ]

    vertical = data[
        "rmse_vertical_m"
    ]

    x = np.arange(
        len(observers)
    )

    width = 0.23

    fig, ax = plt.subplots()

    ax.bar(
        x - width,
        rmse_3d,
        width,
        label="3-D RMSE",
    )

    ax.bar(
        x,
        horizontal,
        width,
        label="Horizontal RMSE",
    )

    ax.bar(
        x + width,
        vertical,
        width,
        label="Vertical RMSE",
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels([
        f"{int(n)} observers"
        for n in observers
    ])

    ax.set_title(
        "Ideal RSSI 3-D Localization"
    )

    ax.set_ylabel(
        "Localization Error [m]"
    )

    ax.legend()

    ax.grid(
        True,
        axis="y",
        alpha=0.3,
    )

    # Scientific scale is appropriate because ideal
    # errors are floating-point residuals.
    ax.ticklabel_format(
        axis="y",
        style="sci",
        scilimits=(0, 0),
    )

    fig.tight_layout()

    save_figure(
        fig,
        "ideal_rssi_localization_accuracy",
    )

    plt.close(
        fig
    )


# ==============================================================
# Ideal availability
# ==============================================================

def plot_ideal_availability(
    data,
):

    observers = data[
        "num_observers"
    ]

    availability = (
        100.0
        * data[
            "availability"
        ]
    )

    x = np.arange(
        len(observers)
    )

    fig, ax = plt.subplots()

    bars = ax.bar(
        x,
        availability,
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels([
        f"{int(n)} observers"
        for n in observers
    ])

    ax.set_ylim(
        0,
        110,
    )

    ax.set_title(
        "Ideal RSSI 3-D Localization Availability"
    )

    ax.set_ylabel(
        "Valid Localization Solutions [%]"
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
                + bar.get_width() / 2
            ),
            value + 2,
            f"{value:.0f}%",
            ha="center",
            va="bottom",
            fontsize=15,
        )

    fig.tight_layout()

    save_figure(
        fig,
        "ideal_rssi_localization_availability",
    )

    plt.close(
        fig
    )


# ==============================================================
# PowerPoint summary figure
# ==============================================================

def plot_ideal_summary(
    data,
):

    observers = data[
        "num_observers"
    ]

    availability = (
        100.0
        * data[
            "availability"
        ]
    )

    condition = data[
        "median_condition_number"
    ]

    rmse = data[
        "rmse_3d_m"
    ]

    fig, ax = plt.subplots()

    ax.axis(
        "off"
    )

    ax.text(
        0.5,
        0.93,
        "Ideal RSSI Localization Baseline",
        ha="center",
        va="center",
        fontsize=24,
        fontweight="bold",
        transform=ax.transAxes,
    )

    ax.text(
        0.5,
        0.84,
        "Perfect RSSI → exact range estimates → multilateration",
        ha="center",
        va="center",
        fontsize=17,
        transform=ax.transAxes,
    )

    # ----------------------------------------------------------
    # Build summary table
    # ----------------------------------------------------------

    table_rows = []

    for (
        n,
        avail,
        cond,
        error,
    ) in zip(
        observers,
        availability,
        condition,
        rmse,
    ):

        if np.isfinite(
            cond
        ):

            condition_text = (
                f"{cond:.2f}"
            )

        else:

            condition_text = (
                "Underdetermined"
            )

        if np.isfinite(
            error
        ):

            if error < 1e-6:

                error_text = (
                    "≈ 0"
                )

            else:

                error_text = (
                    f"{error:.2f} m"
                )

        else:

            error_text = (
                "No solution"
            )

        table_rows.append([
            f"{int(n)}",
            f"{avail:.0f}%",
            condition_text,
            error_text,
        ])

    table = ax.table(
        cellText=table_rows,

        colLabels=[
            "Observers",
            "Availability",
            "Condition Number",
            "3-D RMSE",
        ],

        cellLoc="center",

        colLoc="center",

        bbox=[
            0.08,
            0.34,
            0.84,
            0.38,
        ],
    )

    table.auto_set_font_size(
        False
    )

    table.set_fontsize(
        15
    )

    table.scale(
        1.0,
        1.5,
    )

    # ----------------------------------------------------------
    # Bottom conclusion
    # ----------------------------------------------------------

    ax.text(
        0.5,
        0.19,
        (
            "Key result: ideal ranging alone is not enough — "
            "the observer geometry must provide full 3-D observability."
        ),
        ha="center",
        va="center",
        fontsize=17,
        fontweight="bold",
        wrap=True,
        transform=ax.transAxes,
    )

    ax.text(
        0.5,
        0.10,
        (
            "With sufficient observability, the ideal matched model "
            "recovers the spoofer position to numerical precision."
        ),
        ha="center",
        va="center",
        fontsize=15,
        transform=ax.transAxes,
    )

    fig.tight_layout()

    save_figure(
        fig,
        "ideal_rssi_summary_slide",
    )

    plt.close(
        fig
    )


# ==============================================================
# Main
# ==============================================================

def main():

    configure_style()

    print()
    print("=" * 72)
    print(
        "GENERATING IDEAL RSSI FIGURES"
    )
    print("=" * 72)

    data = load_csv(
        CSV_PATH
    )

    print(
        f"Reading: {CSV_PATH}"
    )

    print(
        f"Rows   : "
        f"{len(data['num_observers'])}"
    )

    plot_ideal_accuracy(
        data
    )

    plot_ideal_availability(
        data
    )

    plot_ideal_summary(
        data
    )

    print()
    print("=" * 72)
    print(
        "Ideal RSSI figures complete."
    )
    print("=" * 72)


if __name__ == "__main__":
    main()
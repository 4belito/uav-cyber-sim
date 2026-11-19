from __future__ import annotations

import matplotlib.pyplot as plt


# PowerPoint-friendly 16:9 figure dimensions.
PPT_FIGSIZE = (12.8, 7.2)

# Smaller option when needed.
PPT_FIGSIZE_COMPACT = (10.67, 6.0)

# Export quality.
PPT_DPI = 250


def apply_presentation_style() -> None:
    """
    Configure Matplotlib defaults for presentation-quality figures.
    """

    plt.rcParams.update({
        "figure.figsize": PPT_FIGSIZE,

        "font.size": 16,

        "axes.titlesize": 20,
        "axes.labelsize": 17,

        "xtick.labelsize": 14,
        "ytick.labelsize": 14,

        "legend.fontsize": 14,

        "lines.linewidth": 2.2,
        "lines.markersize": 7,

        "axes.grid": True,

        "figure.dpi": 120,

        "savefig.dpi": PPT_DPI,

        "savefig.bbox": "tight",

        "savefig.pad_inches": 0.12,
    })
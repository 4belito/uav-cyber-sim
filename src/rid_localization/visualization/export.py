from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt


def ensure_directory(
    path: str | Path,
) -> Path:

    path = Path(path)

    path.mkdir(
        parents=True,
        exist_ok=True,
    )

    return path


def save_figure(
    fig: plt.Figure,
    output_dir: str | Path,
    filename: str,
    save_png: bool = True,
    save_pdf: bool = True,
    dpi: int = 250,
) -> None:

    output_dir = ensure_directory(
        output_dir
    )

    if save_png:

        png_path = (
            output_dir
            / f"{filename}.png"
        )

        fig.savefig(
            png_path,
            dpi=dpi,
            bbox_inches="tight",
        )

        print(
            f"Saved figure: {png_path}"
        )

    if save_pdf:

        pdf_path = (
            output_dir
            / f"{filename}.pdf"
        )

        fig.savefig(
            pdf_path,
            bbox_inches="tight",
        )

        print(
            f"Saved figure: {pdf_path}"
        )
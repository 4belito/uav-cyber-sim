from __future__ import annotations

from pathlib import Path


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[3]
)


RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
)


def experiment_output_dir(
    experiment_group: str,
    experiment_name: str,
) -> Path:

    path = (
        RESULTS_ROOT
        / experiment_group
        / experiment_name
    )

    path.mkdir(
        parents=True,
        exist_ok=True,
    )

    return path


def figure_dir(
    experiment_group: str,
    experiment_name: str,
) -> Path:

    path = (
        experiment_output_dir(
            experiment_group,
            experiment_name,
        )
        / "figures"
    )

    path.mkdir(
        parents=True,
        exist_ok=True,
    )

    return path


def animation_dir(
    experiment_group: str,
    experiment_name: str,
) -> Path:

    path = (
        experiment_output_dir(
            experiment_group,
            experiment_name,
        )
        / "animations"
    )

    path.mkdir(
        parents=True,
        exist_ok=True,
    )

    return path
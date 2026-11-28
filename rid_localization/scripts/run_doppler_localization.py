from __future__ import annotations

import csv
from pathlib import Path

from rid_localization.config.loader import (
    load_config,
)
from rid_localization.experiments.doppler_common import (
    run_doppler_trial,
)


PROJECT_ROOT = (
    Path(__file__).resolve().parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "doppler_localization.yaml"
)

OUTPUT_PATH = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "ideal"
    / "data"
    / "ideal_doppler_summary.csv"
)


def main():

    config = load_config(
        CONFIG_PATH
    )

    result = run_doppler_trial(
        config=config,
        measurement_std_hz=0.0,
        frequency_bias_hz=0.0,
        random_seed=42,
    )

    print()
    print("=" * 76)
    print("IDEAL DOPPLER TEMPORAL LOCALIZATION")
    print("=" * 76)

    print(
        f"Valid               : "
        f"{result.valid}"
    )

    print(
        f"3-D position RMSE   : "
        f"{result.position_rmse_m:.9f} m"
    )

    print(
        f"Horizontal RMSE     : "
        f"{result.horizontal_rmse_m:.9f} m"
    )

    print(
        f"Vertical RMSE       : "
        f"{result.vertical_rmse_m:.9f} m"
    )

    print(
        f"Velocity error      : "
        f"{result.velocity_error_mps:.9f} m/s"
    )

    print(
        f"Doppler residual    : "
        f"{result.residual_rmse_hz:.9f} Hz"
    )

    print(
        f"Condition number    : "
        f"{result.condition_number:.3e}"
    )

    OUTPUT_PATH.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    with OUTPUT_PATH.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "method",
            "position_rmse_m",
            "horizontal_rmse_m",
            "vertical_rmse_m",
            "velocity_error_mps",
            "p95_position_error_m",
            "residual_rmse_hz",
            "condition_number",
            "valid",
        ])

        writer.writerow([
            "Doppler",
            result.position_rmse_m,
            result.horizontal_rmse_m,
            result.vertical_rmse_m,
            result.velocity_error_mps,
            result.p95_position_error_m,
            result.residual_rmse_hz,
            result.condition_number,
            result.valid,
        ])

    print()
    print(
        f"Saved data: {OUTPUT_PATH}"
    )


if __name__ == "__main__":
    main()
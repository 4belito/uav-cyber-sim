from __future__ import annotations

import argparse
import csv

from pathlib import Path

import numpy as np

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.config.loader import (
    load_config,
)
from rid_localization.localization.rssi_localizer import (
    RSSILocalizer,
)
from rid_localization.localization.rssi_range import (
    RSSIRangeEstimator,
)
from rid_localization.metrics.localization import (
    compute_localization_metrics,
)


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)


def parse_arguments():

    parser = argparse.ArgumentParser(
        description=(
            "Run ideal RSSI multilateration experiment."
        )
    )

    parser.add_argument(
        "--config",
        type=str,
        default="configs/rssi_localization_4obs.yaml",
        help="Path to experiment YAML configuration.",
    )

    return parser.parse_args()


def main():

    args = parse_arguments()

    config_path = Path(
        args.config
    )

    if not config_path.is_absolute():
        config_path = (
            PROJECT_ROOT
            / config_path
        )

    # ==========================================================
    # Build and run simulation
    # ==========================================================

    config = load_config(
        config_path
    )

    simulation = build_simulation(
        config
    )

    result = simulation.run()

    if simulation.rssi_sensor is None:
        raise RuntimeError(
            "RSSI sensor must be enabled."
        )

    # ==========================================================
    # RSSI -> range estimator
    # ==========================================================

    range_estimator = (
        RSSIRangeEstimator(
            propagation_model=(
                simulation
                .rssi_sensor
                .propagation_model
            ),
            tx_power_dbm=(
                simulation.tx_power_dbm
            ),
            carrier_frequency_hz=(
                simulation
                .carrier_frequency_hz
            ),
        )
    )

    # ==========================================================
    # RSSI multilateration
    # ==========================================================

    localizer = RSSILocalizer(
        range_estimator=range_estimator
    )

    localization = (
        localizer.localize(
            result
        )
    )

    # ==========================================================
    # Metrics
    # ==========================================================

    metrics = (
        compute_localization_metrics(
            simulation_result=result,
            localization_result=localization,
        )
    )
        # ==========================================================
    # Common experiment quantities
    # ==========================================================

    n_observers = len(
        result.observer_positions
    )

    finite_condition = (
        localization.condition_number[
            np.isfinite(
                localization.condition_number
            )
        ]
    )

    # ==========================================================
    # Save summary data
    # ==========================================================

    output_dir = (
        PROJECT_ROOT
        / "results"
        / "rssi"
        / "ideal"
        / "data"
    )

    output_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    summary_path = (
        output_dir
        / "ideal_localization_summary.csv"
    )

    with summary_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "num_observers",
            "samples",
            "availability",
            "rmse_3d_m",
            "rmse_horizontal_m",
            "rmse_vertical_m",
            "mean_error_m",
            "median_error_m",
            "p95_error_m",
            "max_error_m",
            "median_condition_number",
            "max_condition_number",
        ])

        finite_condition = (
            localization.condition_number[
                np.isfinite(
                    localization.condition_number
                )
            ]
        )

        writer.writerow([
            "RSSI",
            n_observers,
            len(result.time),
            metrics.availability,
            metrics.rmse_3d_m,
            metrics.rmse_horizontal_m,
            metrics.rmse_vertical_m,
            metrics.mean_error_m,
            metrics.median_error_m,
            metrics.p95_error_m,
            metrics.max_error_m,
            (
                np.median(finite_condition)
                if len(finite_condition)
                else np.nan
            ),
            (
                np.max(finite_condition)
                if len(finite_condition)
                else np.nan
            ),
        ])

    print(
        f"Saved data: {summary_path}"
    )

    # ==========================================================
    # Report
    # ==========================================================

    # n_observers = len(
    #     result.observer_positions
    # )

    print()
    print("=" * 72)
    print("IDEAL RSSI 3-D LOCALIZATION")
    print("=" * 72)

    print(
        f"Configuration       : "
        f"{config_path.name}"
    )

    print(
        f"Observers           : "
        f"{n_observers}"
    )

    print(
        f"Samples             : "
        f"{len(result.time)}"
    )

    print(
        f"Valid solutions     : "
        f"{np.sum(localization.valid)}"
        f"/{len(localization.valid)}"
    )

    print(
        f"Availability        : "
        f"{100.0 * metrics.availability:.2f} %"
    )

    print()

    print("Observability")
    print("-" * 72)

    unique_ranks, counts = np.unique(
        localization.rank,
        return_counts=True,
    )

    for rank, count in zip(
        unique_ranks,
        counts,
    ):

        print(
            f"Rank {rank}: "
            f"{count} samples"
        )

    # finite_condition = (
    #     localization.condition_number[
    #         np.isfinite(
    #             localization.condition_number
    #         )
    #     ]
    # )

    if len(finite_condition) > 0:

        print(
            f"Median condition no.: "
            f"{np.median(finite_condition):.3f}"
        )

        print(
            f"Max condition no.   : "
            f"{np.max(finite_condition):.3f}"
        )

    else:

        print(
            "Condition number     : "
            "not finite / underdetermined"
        )

    print()
    print("Localization Error")
    print("-" * 72)

    if metrics.availability > 0:

        print(
            f"3-D RMSE            : "
            f"{metrics.rmse_3d_m:.12f} m"
        )

        print(
            f"Horizontal RMSE     : "
            f"{metrics.rmse_horizontal_m:.12f} m"
        )

        print(
            f"Vertical RMSE       : "
            f"{metrics.rmse_vertical_m:.12f} m"
        )

        print(
            f"Mean error          : "
            f"{metrics.mean_error_m:.12f} m"
        )

        print(
            f"Median error        : "
            f"{metrics.median_error_m:.12f} m"
        )

        print(
            f"95th percentile     : "
            f"{metrics.p95_error_m:.12f} m"
        )

        print(
            f"Maximum error       : "
            f"{metrics.max_error_m:.12f} m"
        )

    else:

        print(
            "No valid unconstrained "
            "3-D localization solutions."
        )

    # ==========================================================
    # Range inversion check
    # ==========================================================

    print()
    print("RSSI -> Range Consistency")
    print("-" * 72)

    for observer_id in (
        result.observer_positions
    ):

        true_range = (
            result.distances[
                observer_id
            ]
        )

        estimated_range = (
            localization
            .estimated_ranges[
                observer_id
            ]
        )

        error = np.abs(
            estimated_range
            - true_range
        )

        print(
            f"{observer_id:8s}: "
            f"max range error = "
            f"{np.nanmax(error):.12f} m"
        )


if __name__ == "__main__":
    main()
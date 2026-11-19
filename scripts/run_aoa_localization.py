from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.config.loader import (
    load_config,
)
from rid_localization.localization.aoa_localizer import (
    AoALocalizer,
)
from rid_localization.metrics.localization import (
    compute_localization_metrics,
)
from rid_localization.sensors.antenna_array import (
    UniformRectangularArray,
)
from rid_localization.sensors.aoa import (
    AoASensor,
)
from rid_localization.sensors.aoa_phase_estimator import (
    PhaseDirectionEstimator,
)


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "aoa_localization.yaml"
)


def main():

    config = load_config(
        CONFIG_PATH
    )

    # ==========================================================
    # Run physical trajectory simulation
    # ==========================================================

    simulation = build_simulation(
        config
    )

    result = simulation.run()

    frequency = float(
        config["radio"][
            "carrier_frequency_hz"
        ]
    )

    wavelength = (
        UniformRectangularArray
        .wavelength_m(
            frequency
        )
    )

    spacing = (
        config["array"][
            "spacing_wavelengths"
        ]
        * wavelength
    )

    antenna_array = (
        UniformRectangularArray(
            rows=config["array"]["rows"],
            columns=config["array"]["columns"],
            spacing_m=spacing,
        )
    )

    aoa_sensor = AoASensor(
        antenna_array=antenna_array,
        carrier_frequency_hz=frequency,
        phase_noise_std_deg=(
            config["sensor"][
                "phase_noise_std_deg"
            ]
        ),
        random_generator=(
            np.random.default_rng(
                config["simulation"][
                    "random_seed"
                ]
            )
        ),
    )

    phase_estimator = (
        PhaseDirectionEstimator(
            antenna_array=antenna_array,
            carrier_frequency_hz=frequency,
        )
    )

    # ==========================================================
    # Generate phase measurements
    # ==========================================================

    phase_measurements = {
        observer_id: []
        for observer_id
        in result.observer_positions
    }

    observer_attitudes = {
        observer_id: []
        for observer_id
        in result.observer_positions
    }

    for k, time_value in enumerate(
        result.time
    ):

        # Spoofer state needed only by the physical sensor.
        simulation.spoofer.update(
            time_value
        )

        tx_state = (
            simulation.spoofer.state
        )

        for observer in (
            simulation.observers
        ):

            observer.update(
                time_value
            )

            rx_state = (
                observer.state
            )

            measurement = (
                aoa_sensor.measure(
                    observer_id=(
                        observer.vehicle_id
                    ),
                    timestamp=time_value,
                    tx_state=tx_state,
                    rx_state=rx_state,
                )
            )

            phase_measurements[
                observer.vehicle_id
            ].append(
                measurement.value
            )

            observer_attitudes[
                observer.vehicle_id
            ].append([
                rx_state.roll,
                rx_state.pitch,
                rx_state.yaw,
            ])

    for observer_id in phase_measurements:

        phase_measurements[
            observer_id
        ] = np.asarray(
            phase_measurements[
                observer_id
            ]
        )

        observer_attitudes[
            observer_id
        ] = np.asarray(
            observer_attitudes[
                observer_id
            ]
        )

    # ==========================================================
    # Localize
    # ==========================================================

    localizer = AoALocalizer(
        phase_estimator
    )

    localization = (
        localizer.localize(
            simulation_result=result,
            phase_measurements=(
                phase_measurements
            ),
            observer_attitudes=(
                observer_attitudes
            ),
        )
    )

    metrics = (
        compute_localization_metrics(
            simulation_result=result,
            localization_result=(
                localization
            ),
        )
    )

    # ==========================================================
    # Report
    # ==========================================================

    n_observers = len(
        result.observer_positions
    )

    finite_condition = (
        localization.condition_number[
            np.isfinite(
                localization
                .condition_number
            )
        ]
    )

    print()
    print("=" * 76)
    print("IDEAL PHASE-BASED AoA LOCALIZATION")
    print("=" * 76)

    print(
        f"Observers          : "
        f"{n_observers}"
    )

    print(
        f"Array              : "
        f"{antenna_array.rows} x "
        f"{antenna_array.columns}"
    )

    print(
        f"Element spacing    : "
        f"{100 * spacing:.3f} cm"
    )

    print(
        f"Phase noise        : "
        f"{config['sensor']['phase_noise_std_deg']:.3f} deg"
    )

    print(
        f"Valid solutions    : "
        f"{np.sum(localization.valid)}"
        f"/{len(localization.valid)}"
    )

    print(
        f"Availability       : "
        f"{100 * metrics.availability:.2f} %"
    )

    print()

    unique_ranks, counts = np.unique(
        localization.rank,
        return_counts=True,
    )

    print("Observability")
    print("-" * 76)

    for rank, count in zip(
        unique_ranks,
        counts,
    ):

        print(
            f"Rank {rank}: "
            f"{count} samples"
        )

    if len(finite_condition):

        print(
            f"Median condition no.: "
            f"{np.median(finite_condition):.3f}"
        )

        print(
            f"Max condition no.   : "
            f"{np.max(finite_condition):.3f}"
        )

    print()
    print("Localization Error")
    print("-" * 76)

    print(
        f"3-D RMSE           : "
        f"{metrics.rmse_3d_m:.12f} m"
    )

    print(
        f"Horizontal RMSE    : "
        f"{metrics.rmse_horizontal_m:.12f} m"
    )

    print(
        f"Vertical RMSE      : "
        f"{metrics.rmse_vertical_m:.12f} m"
    )

    print(
        f"Median error       : "
        f"{metrics.median_error_m:.12f} m"
    )

    print(
        f"P95 error          : "
        f"{metrics.p95_error_m:.12f} m"
    )

    print(
        f"Maximum error      : "
        f"{metrics.max_error_m:.12f} m"
    )

    # ==========================================================
    # Save ideal summary
    # ==========================================================

    output_dir = (
        PROJECT_ROOT
        / "results"
        / "aoa"
        / "ideal"
        / "data"
    )

    output_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    output_path = (
        output_dir
        / "ideal_aoa_summary.csv"
    )

    with output_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "num_observers",
            "array_rows",
            "array_columns",
            "spacing_wavelengths",
            "phase_noise_std_deg",
            "availability",
            "rmse_3d_m",
            "rmse_horizontal_m",
            "rmse_vertical_m",
            "median_error_m",
            "p95_error_m",
            "max_error_m",
            "median_condition_number",
            "max_condition_number",
        ])

        writer.writerow([
            "AoA",
            n_observers,
            antenna_array.rows,
            antenna_array.columns,
            config["array"][
                "spacing_wavelengths"
            ],
            config["sensor"][
                "phase_noise_std_deg"
            ],
            metrics.availability,
            metrics.rmse_3d_m,
            metrics.rmse_horizontal_m,
            metrics.rmse_vertical_m,
            metrics.median_error_m,
            metrics.p95_error_m,
            metrics.max_error_m,
            (
                np.median(
                    finite_condition
                )
                if len(
                    finite_condition
                )
                else np.nan
            ),
            (
                np.max(
                    finite_condition
                )
                if len(
                    finite_condition
                )
                else np.nan
            ),
        ])

    print()
    print(
        f"Saved data: {output_path}"
    )


if __name__ == "__main__":
    main()
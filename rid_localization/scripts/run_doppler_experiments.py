from __future__ import annotations

import csv
from copy import deepcopy
from pathlib import Path

import numpy as np

from rid_localization.config.loader import (
    load_config,
)
from rid_localization.experiments.doppler_common import (
    run_doppler_trial,
    summarize_trials,
)
from rid_localization.experiments.doppler_scenarios import (
    apply_geometry,
    make_uniform_observers,
)


PROJECT_ROOT = (
    Path(__file__).resolve().parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "doppler_experiments.yaml"
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
)


def run_trials(
    config,
    n_trials,
    base_seed,
    noise_hz,
    bias_hz,
):

    return [
        run_doppler_trial(
            config=config,
            measurement_std_hz=(
                noise_hz
            ),
            frequency_bias_hz=(
                bias_hz
            ),
            random_seed=(
                base_seed + trial
            ),
        )
        for trial in range(
            n_trials
        )
    ]


def save_rows(
    path,
    fieldnames,
    rows,
):

    path.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    with path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fieldnames,
        )

        writer.writeheader()

        writer.writerows(
            rows
        )

    print(
        f"Saved data: {path}"
    )


def main():

    experiment = load_config(
        CONFIG_PATH
    )["experiment"]

    base_config = load_config(
        PROJECT_ROOT
        / experiment[
            "base_config"
        ]
    )

    n_trials = int(
        experiment[
            "monte_carlo_trials"
        ]
    )

    base_seed = int(
        experiment[
            "base_seed"
        ]
    )

    representative_noise = float(
        experiment[
            "representative_noise_hz"
        ]
    )

    # ==========================================================
    # D2 — Frequency measurement noise
    # ==========================================================

    print()
    print("=" * 100)
    print("D2 — DOPPLER FREQUENCY-NOISE SENSITIVITY")
    print("=" * 100)

    noise_rows = []

    for index, noise in enumerate(
        experiment[
            "frequency_noise_hz"
        ]
    ):

        trials = run_trials(
            config=base_config,
            n_trials=n_trials,
            base_seed= base_seed,
            noise_hz=float(
                noise
            ),
            bias_hz=0.0,
        )

        summary = (
            summarize_trials(
                trials
            )
        )

        row = {
            "noise_std_hz":
                float(noise),

            **summary,
        }

        noise_rows.append(
            row
        )

        print(
            f"sigma_f = "
            f"{noise:6.2f} Hz"
            f" | RMSE = "
            f"{summary['position_rmse_m_mean']:9.3f} m"
            f" | VEL = "
            f"{summary['velocity_error_mps_mean']:7.4f} m/s"
            f" | P95 = "
            f"{summary['p95_position_error_m_mean']:9.3f} m"
            f" | avail = "
            f"{100*summary['availability']:6.2f}%"
        )

    save_rows(
        RESULTS_ROOT
        / "noise"
        / "data"
        / "doppler_noise_summary.csv",
        list(
            noise_rows[0].keys()
        ),
        noise_rows,
    )

    # ==========================================================
    # D3 — Geometry
    # ==========================================================

    print()
    print("=" * 100)
    print("D3 — DOPPLER GEOMETRY SENSITIVITY")
    print("=" * 100)

    geometry_rows = []

    for index, geometry in enumerate(
        experiment[
            "geometries"
        ]
    ):

        config = deepcopy(
            base_config
        )

        apply_geometry(
            config,
            geometry,
        )

        trials = run_trials(
            config=config,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + 1_000_000
                + index * 100_000
            ),
            noise_hz=(
                representative_noise
            ),
            bias_hz=0.0,
        )

        summary = summarize_trials(
            trials
        )

        row = {
            "geometry":
                geometry,

            **summary,
        }

        geometry_rows.append(
            row
        )

        print(
            f"{geometry:16s}"
            f" | RMSE = "
            f"{summary['position_rmse_m_mean']:9.3f} m"
            f" | P95 = "
            f"{summary['p95_position_error_m_mean']:9.3f} m"
            f" | cond = "
            f"{summary['condition_number_mean']:.3e}"
        )

    save_rows(
        RESULTS_ROOT
        / "geometry"
        / "data"
        / "doppler_geometry_summary.csv",
        list(
            geometry_rows[0].keys()
        ),
        geometry_rows,
    )

    # ==========================================================
    # D4 — Observer count
    # ==========================================================

    print()
    print("=" * 100)
    print("D4 — DOPPLER OBSERVER-COUNT SENSITIVITY")
    print("=" * 100)

    count_rows = []

    for index, count in enumerate(
        experiment[
            "observer_counts"
        ]
    ):

        config = deepcopy(
            base_config
        )

        config["observers"] = (
            make_uniform_observers(
                int(count),
                speed_mps=10.0,
            )
        )

        trials = run_trials(
            config=config,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + 2_000_000
                + index * 100_000
            ),
            noise_hz=(
                representative_noise
            ),
            bias_hz=0.0,
        )

        summary = summarize_trials(
            trials
        )

        row = {
            "num_observers":
                int(count),

            **summary,
        }

        count_rows.append(
            row
        )

        print(
            f"N = {count:2d}"
            f" | RMSE = "
            f"{summary['position_rmse_m_mean']:9.3f} m"
            f" | P95 = "
            f"{summary['p95_position_error_m_mean']:9.3f} m"
            f" | avail = "
            f"{100*summary['availability']:6.2f}%"
        )

    save_rows(
        RESULTS_ROOT
        / "observer_count"
        / "data"
        / "doppler_observer_count_summary.csv",
        list(
            count_rows[0].keys()
        ),
        count_rows,
    )

    # ==========================================================
    # D5 — Observer motion / speed
    # ==========================================================

    print()
    print("=" * 100)
    print("D5 — OBSERVER MOTION SENSITIVITY")
    print("=" * 100)

    motion_rows = []

    for index, speed in enumerate(
        experiment[
            "observer_speeds_mps"
        ]
    ):

        config = deepcopy(
            base_config
        )

        if float(speed) == 0.0:

            # Stationary observers distributed around
            # the operating volume.
            config["observers"] = [
                {
                    "id": "UAV_1",
                    "trajectory": {
                        "type": "stationary",
                        "position_m":
                            [180, 0, 60],
                    },
                },
                {
                    "id": "UAV_2",
                    "trajectory": {
                        "type": "stationary",
                        "position_m":
                            [-90, 156, 100],
                    },
                },
                {
                    "id": "UAV_3",
                    "trajectory": {
                        "type": "stationary",
                        "position_m":
                            [-90, -156, 140],
                    },
                },
            ]

        else:

            config["observers"] = (
                make_uniform_observers(
                    3,
                    speed_mps=float(
                        speed
                    ),
                )
            )

        trials = run_trials(
            config=config,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + 3_000_000
                + index * 100_000
            ),
            noise_hz=(
                representative_noise
            ),
            bias_hz=0.0,
        )

        summary = summarize_trials(
            trials
        )

        row = {
            "observer_speed_mps":
                float(speed),

            **summary,
        }

        motion_rows.append(
            row
        )

        print(
            f"speed = "
            f"{speed:5.1f} m/s"
            f" | RMSE = "
            f"{summary['position_rmse_m_mean']:9.3f} m"
            f" | P95 = "
            f"{summary['p95_position_error_m_mean']:9.3f} m"
            f" | cond = "
            f"{summary['condition_number_mean']:.3e}"
        )

    save_rows(
        RESULTS_ROOT
        / "mobility"
        / "data"
        / "doppler_mobility_summary.csv",
        list(
            motion_rows[0].keys()
        ),
        motion_rows,
    )

    # ==========================================================
    # D6 — Carrier-frequency offset
    # ==========================================================

    print()
    print("=" * 100)
    print("D6 — CARRIER-FREQUENCY OFFSET SENSITIVITY")
    print("=" * 100)

    bias_rows = []

    for index, bias in enumerate(
        experiment[
            "frequency_bias_hz"
        ]
    ):

        trials = run_trials(
            config=base_config,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + 4_000_000
                + index * 100_000
            ),
            noise_hz=(
                representative_noise
            ),
            bias_hz=float(
                bias
            ),
        )

        summary = summarize_trials(
            trials
        )

        row = {
            "frequency_bias_hz":
                float(bias),

            **summary,
        }

        bias_rows.append(
            row
        )

        print(
            f"bias = "
            f"{bias:6.1f} Hz"
            f" | RMSE = "
            f"{summary['position_rmse_m_mean']:9.3f} m"
            f" | VEL = "
            f"{summary['velocity_error_mps_mean']:7.4f} m/s"
            f" | residual = "
            f"{summary['residual_rmse_hz_mean']:8.3f} Hz"
        )

    save_rows(
        RESULTS_ROOT
        / "frequency_bias"
        / "data"
        / "doppler_frequency_bias_summary.csv",
        list(
            bias_rows[0].keys()
        ),
        bias_rows,
    )


if __name__ == "__main__":
    main()
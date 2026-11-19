from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

from rid_localization.differential_game.game_model import (
    GameParameters,
)

from rid_localization.differential_game.ukf_doppler import (
    UKFParameters,
)

from rid_localization.differential_game.closed_loop_ukf_suite import (
    ClosedLoopSuiteConfig,
    run_closed_loop_case,
)


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

OUTPUT_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "differential_game"
    / "closed_loop_ukf_suite"
)

RUNS_ROOT = (
    OUTPUT_ROOT
    / "runs"
)


CASES = [
    "random_random",
    "optimal_observers",
    "optimal_spoofer",
    "zero_sum",
]


LABELS = {
    "random_random":
        "Random / Random",

    "optimal_observers":
        "Optimal Observer / Random",

    "optimal_spoofer":
        "Random / Evasive",

    "zero_sum":
        "Zero-Sum",
}


def rmse(values):

    values = np.asarray(
        values,
        dtype=float,
    )

    return float(
        np.sqrt(
            np.mean(
                values**2
            )
        )
    )


def summarize(
    case_name,
    result,
):

    return {
        "case":
            case_name,

        "position_rmse_m":
            rmse(
                result[
                    "position_error_m"
                ]
            ),

        "horizontal_rmse_m":
            rmse(
                result[
                    "horizontal_error_m"
                ]
            ),

        "vertical_rmse_m":
            rmse(
                result[
                    "vertical_error_m"
                ]
            ),

        "velocity_rmse_mps":
            rmse(
                result[
                    "velocity_error_mps"
                ]
            ),

        "p95_position_error_m":
            float(
                np.percentile(
                    result[
                        "position_error_m"
                    ],
                    95.0,
                )
            ),

        "update_acceptance":
            float(
                np.mean(
                    result[
                        "update_accepted"
                    ]
                )
            ),

        "final_accumulated_logdet":
            float(
                result[
                    "fim_logdet_accumulated"
                ][-1]
            ),

        "final_lambda_min":
            float(
                result[
                    "fim_lambda_min"
                ][-1]
            ),

        "final_posterior_information":
            float(
                result[
                    "posterior_information"
                ][-1]
            ),

        "median_nis":
            float(
                np.nanmedian(
                    result[
                        "nis"
                    ]
                )
            ),

        "mean_solver_time_s":
            float(
                np.mean(
                    result[
                        "solver_time_s"
                    ][
                        result[
                            "solver_time_s"
                        ]
                        >
                        0
                    ]
                )
            )
            if np.any(
                result[
                    "solver_time_s"
                ]
                >
                0
            )
            else 0.0,

        "solver_convergence_fraction":
            float(
                np.mean(
                    result[
                        "solver_converged"
                    ]
                )
            ),
    }


def print_summary(
    rows,
):

    print()
    print("=" * 165)

    print(
        "FOUR-CASE CLOSED-LOOP UKF COMPARISON"
    )

    print("=" * 165)

    print(
        f"{'Case':<27}"
        f"{'RMSE [m]':>12}"
        f"{'H [m]':>11}"
        f"{'V [m]':>11}"
        f"{'Vel [m/s]':>13}"
        f"{'P95 [m]':>12}"
        f"{'Accept':>10}"
        f"{'logdet J':>13}"
        f"{'lambda min':>13}"
        f"{'-logdet P':>13}"
        f"{'NIS':>10}"
    )

    print("-" * 165)

    for row in rows:

        print(
            f"{LABELS[row['case']]:<27}"
            f"{row['position_rmse_m']:12.2f}"
            f"{row['horizontal_rmse_m']:11.2f}"
            f"{row['vertical_rmse_m']:11.2f}"
            f"{row['velocity_rmse_mps']:13.3f}"
            f"{row['p95_position_error_m']:12.2f}"
            f"{100 * row['update_acceptance']:9.1f}%"
            f"{row['final_accumulated_logdet']:13.3f}"
            f"{row['final_lambda_min']:13.3e}"
            f"{row['final_posterior_information']:13.3f}"
            f"{row['median_nis']:10.3f}"
        )


def main():

    RUNS_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    game_parameters = (
        GameParameters()
    )

    ukf_parameters = (
        UKFParameters(
            carrier_frequency_hz=2.437e9,

            doppler_noise_std_hz=1.0,

            process_accel_std_mps2=1.5,

            initial_position_std_m=300.0,

            initial_velocity_std_mps=10.0,

            alpha=0.3,

            beta=2.0,

            kappa=0.0,

            enable_nis_gate=True,

            nis_gate=16.27,
        )
    )

    config = (
        ClosedLoopSuiteConfig(
            mission_s=60.0,

            dt=0.5,

            replan_s=2.0,

            game_horizon_s=8.0,

            game_max_iterations=18,

            game_step_size=0.15,

            game_tolerance=1.0e-3,

            random_seed=42,

            measurement_noise_seed=2026,

            random_control_hold_s=2.0,
        )
    )

    rows = []

    print()
    print("=" * 100)
    print("FOUR-CASE CLOSED-LOOP UKF EXPERIMENT")
    print("=" * 100)

    for case_name in CASES:

        print()
        print("-" * 100)

        print(
            f"Running: {LABELS[case_name]}"
        )

        print("-" * 100)

        result = (
            run_closed_loop_case(
                case_name=case_name,

                game_parameters=(
                    game_parameters
                ),

                ukf_parameters=(
                    ukf_parameters
                ),

                config=config,
            )
        )

        case_root = (
            RUNS_ROOT
            / case_name
        )

        case_root.mkdir(
            parents=True,
            exist_ok=True,
        )

        path = (
            case_root
            / "trajectory.npz"
        )

        np.savez_compressed(
            path,
            **result,
        )

        row = summarize(
            case_name,
            result,
        )

        rows.append(
            row
        )

        print(
            f"3-D RMSE   : "
            f"{row['position_rmse_m']:.2f} m"
        )

        print(
            f"P95         : "
            f"{row['p95_position_error_m']:.2f} m"
        )

        print(
            f"UKF accept  : "
            f"{100 * row['update_acceptance']:.1f}%"
        )

        print(
            f"Final logdet: "
            f"{row['final_accumulated_logdet']:.3f}"
        )

    # -----------------------------------------------------------------
    # Save summary
    # -----------------------------------------------------------------

    summary_path = (
        OUTPUT_ROOT
        / "summary.csv"
    )

    with summary_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=list(
                rows[0].keys()
            ),
        )

        writer.writeheader()

        writer.writerows(
            rows
        )

    print_summary(
        rows
    )

    settings = {
        "mission_s":
            config.mission_s,

        "dt":
            config.dt,

        "replan_s":
            config.replan_s,

        "game_horizon_s":
            config.game_horizon_s,

        "doppler_noise_std_hz":
            ukf_parameters.doppler_noise_std_hz,

        "process_accel_std_mps2":
            ukf_parameters.process_accel_std_mps2,
    }

    with (
        OUTPUT_ROOT
        / "settings.json"
    ).open(
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            settings,
            file,
            indent=2,
        )

    print()
    print(
        f"Results saved under:\n"
        f"{OUTPUT_ROOT}"
    )


if __name__ == "__main__":
    main()
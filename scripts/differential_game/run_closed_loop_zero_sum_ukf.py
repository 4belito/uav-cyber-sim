from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from rid_localization.differential_game.game_model import (
    GameParameters,
)

from rid_localization.differential_game.closed_loop_zero_sum import (
    ClosedLoopConfig,
    run_closed_loop_zero_sum,
)

from rid_localization.differential_game.ukf_doppler import (
    UKFParameters,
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
    / "closed_loop_zero_sum_ukf"
)


def rmse(
    values,
):

    return float(
        np.sqrt(
            np.mean(
                np.asarray(
                    values
                ) ** 2
            )
        )
    )


def main():

    OUTPUT_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    # -----------------------------------------------------------------
    # IMPORTANT:
    #
    # These should match the GameParameters values used in your
    # successful four-case experiment.
    #
    # If GameParameters already has these defaults, GameParameters()
    # is sufficient.
    # -----------------------------------------------------------------

    game_parameters = (
        GameParameters()
    )

    ukf_parameters = (
        UKFParameters(
            carrier_frequency_hz=(
                2.437e9
            ),

            doppler_noise_std_hz=(
                1.0
            ),

            process_accel_std_mps2=(
                1.5
            ),

            initial_position_std_m=(
                300.0
            ),

            initial_velocity_std_mps=(
                10.0
            ),

            alpha=(
                0.3
            ),

            beta=(
                2.0
            ),

            kappa=(
                0.0
            ),

            enable_nis_gate=(
                True
            ),

            nis_gate=(
                16.27
            ),
        )
    )

    config = (
        ClosedLoopConfig(
            mission_s=(
                60.0
            ),

            dt=(
                0.5
            ),

            replan_s=(
                2.0
            ),

            game_horizon_s=(
                8.0
            ),

            game_max_iterations=(
                18
            ),

            game_step_size=(
                0.15
            ),

            game_tolerance=(
                1.0e-3
            ),

            random_seed=(
                42
            ),

            measurement_noise_seed=(
                2026
            ),
        )
    )

    print()
    print("=" * 90)

    print(
        "CLOSED-LOOP ZERO-SUM DOPPLER GAME WITH UKF"
    )

    print("=" * 90)

    print(
        f"Mission             : "
        f"{config.mission_s:.1f} s"
    )

    print(
        f"Simulation dt       : "
        f"{config.dt:.2f} s"
    )

    print(
        f"Replan interval     : "
        f"{config.replan_s:.2f} s"
    )

    print(
        f"Game horizon        : "
        f"{config.game_horizon_s:.2f} s"
    )

    print(
        f"Doppler noise       : "
        f"{ukf_parameters.doppler_noise_std_hz:.2f} Hz"
    )

    print(
        f"Process accel std   : "
        f"{ukf_parameters.process_accel_std_mps2:.2f} m/s^2"
    )

    print()

    result = (
        run_closed_loop_zero_sum(
            game_parameters=(
                game_parameters
            ),

            ukf_parameters=(
                ukf_parameters
            ),

            config=(
                config
            ),
        )
    )

    output_path = (
        OUTPUT_ROOT
        / "closed_loop_run.npz"
    )

    np.savez_compressed(
        output_path,
        **result,
    )

    summary = {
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

        "ukf_update_acceptance":
            float(
                np.mean(
                    result[
                        "update_accepted"
                    ]
                )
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
            ),

        "solver_convergence_fraction":
            float(
                np.mean(
                    result[
                        "solver_converged"
                    ]
                )
            ),
    }

    summary_path = (
        OUTPUT_ROOT
        / "summary.json"
    )

    with summary_path.open(
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            summary,
            file,
            indent=4,
        )

    print()
    print("=" * 90)

    print(
        "RESULT"
    )

    print("=" * 90)

    print(
        f"3-D RMSE           : "
        f"{summary['position_rmse_m']:.2f} m"
    )

    print(
        f"Horizontal RMSE    : "
        f"{summary['horizontal_rmse_m']:.2f} m"
    )

    print(
        f"Vertical RMSE      : "
        f"{summary['vertical_rmse_m']:.2f} m"
    )

    print(
        f"Velocity RMSE      : "
        f"{summary['velocity_rmse_mps']:.3f} m/s"
    )

    print(
        f"P95 position error : "
        f"{summary['p95_position_error_m']:.2f} m"
    )

    print(
        f"UKF acceptance     : "
        f"{100 * summary['ukf_update_acceptance']:.1f}%"
    )

    print(
        f"Median NIS         : "
        f"{summary['median_nis']:.3f}"
    )

    print()
    print(
        f"Saved: {output_path}"
    )


if __name__ == "__main__":
    main()
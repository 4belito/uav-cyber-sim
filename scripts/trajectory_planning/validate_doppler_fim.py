from __future__ import annotations

import numpy as np

from rid_localization.planning.doppler_information import (
    accumulate_information,
    doppler_state_jacobian,
    fim_metrics,
    predict_doppler_hz,
)


CARRIER_FREQUENCY_HZ = 2.437e9

FINITE_DIFFERENCE_STEP_POSITION_M = (
    1e-4
)

FINITE_DIFFERENCE_STEP_VELOCITY_MPS = (
    1e-5
)


# ==============================================================
# Doppler evaluated from full target state
# ==============================================================

def doppler_from_state(
    state,
    observer_position,
    observer_velocity,
    elapsed_time_s,
):

    state = np.asarray(
        state,
        dtype=float,
    )

    p0 = state[:3]
    velocity = state[3:]

    target_position = (
        p0
        + velocity
        * elapsed_time_s
    )

    return predict_doppler_hz(
        target_position=target_position,
        target_velocity=velocity,
        observer_position=observer_position,
        observer_velocity=observer_velocity,
        carrier_frequency_hz=(
            CARRIER_FREQUENCY_HZ
        ),
    )


# ==============================================================
# Numerical Jacobian
# ==============================================================

def finite_difference_jacobian(
    state,
    observer_position,
    observer_velocity,
    elapsed_time_s,
):

    state = np.asarray(
        state,
        dtype=float,
    )

    H = np.zeros(
        (
            1,
            6,
        )
    )

    for index in range(
        6
    ):

        if index < 3:

            step = (
                FINITE_DIFFERENCE_STEP_POSITION_M
            )

        else:

            step = (
                FINITE_DIFFERENCE_STEP_VELOCITY_MPS
            )

        plus = state.copy()
        minus = state.copy()

        plus[index] += step
        minus[index] -= step

        f_plus = doppler_from_state(
            state=plus,
            observer_position=observer_position,
            observer_velocity=observer_velocity,
            elapsed_time_s=elapsed_time_s,
        )

        f_minus = doppler_from_state(
            state=minus,
            observer_position=observer_position,
            observer_velocity=observer_velocity,
            elapsed_time_s=elapsed_time_s,
        )

        H[
            0,
            index,
        ] = (
            f_plus
            - f_minus
        ) / (
            2.0
            * step
        )

    return H


# ==============================================================
# Analytic vs finite difference
# ==============================================================

def validate_jacobian():

    print()
    print("=" * 80)
    print(
        "DOPPLER JACOBIAN VALIDATION"
    )
    print("=" * 80)

    cases = [
        {
            "name":
                "General 3-D",

            "state":
                np.array([
                    120.0,
                    70.0,
                    160.0,
                    4.0,
                    2.0,
                    0.3,
                ]),

            "observer_position":
                np.array([
                    -100.0,
                    50.0,
                    90.0,
                ]),

            "observer_velocity":
                np.array([
                    3.0,
                    8.0,
                    0.5,
                ]),

            "time":
                4.0,
        },

        {
            "name":
                "Different geometry",

            "state":
                np.array([
                    -80.0,
                    140.0,
                    100.0,
                    5.0,
                    -1.0,
                    0.2,
                ]),

            "observer_position":
                np.array([
                    160.0,
                    -40.0,
                    130.0,
                ]),

            "observer_velocity":
                np.array([
                    -4.0,
                    6.0,
                    -0.2,
                ]),

            "time":
                7.5,
        },
    ]

    passed = True

    for case in cases:

        state = case[
            "state"
        ]

        H_analytic = (
            doppler_state_jacobian(
                initial_target_position=(
                    state[:3]
                ),
                target_velocity=(
                    state[3:]
                ),
                observer_position=(
                    case[
                        "observer_position"
                    ]
                ),
                observer_velocity=(
                    case[
                        "observer_velocity"
                    ]
                ),
                elapsed_time_s=(
                    case[
                        "time"
                    ]
                ),
                carrier_frequency_hz=(
                    CARRIER_FREQUENCY_HZ
                ),
            )
        )

        H_numeric = (
            finite_difference_jacobian(
                state=state,
                observer_position=(
                    case[
                        "observer_position"
                    ]
                ),
                observer_velocity=(
                    case[
                        "observer_velocity"
                    ]
                ),
                elapsed_time_s=(
                    case[
                        "time"
                    ]
                ),
            )
        )

        error = np.max(
            np.abs(
                H_analytic
                - H_numeric
            )
        )

        print()
        print(
            case[
                "name"
            ]
        )

        print(
            "  Analytic H :",
            np.array2string(
                H_analytic,
                precision=8,
            ),
        )

        print(
            "  Numeric H  :",
            np.array2string(
                H_numeric,
                precision=8,
            ),
        )

        print(
            f"  Max error  : "
            f"{error:.3e}"
        )

        case_pass = (
            error < 1e-6
        )

        print(
            "  Result     : "
            + (
                "PASS"
                if case_pass
                else "FAIL"
            )
        )

        passed = (
            passed
            and case_pass
        )

    return passed


# ==============================================================
# Radial vs transverse motion
# ==============================================================

def demonstrate_motion_information():

    print()
    print("=" * 80)
    print(
        "RADIAL VS TRANSVERSE MOTION"
    )
    print("=" * 80)

    target_position = np.array([
        100.0,
        0.0,
        100.0,
    ])

    target_velocity = np.zeros(
        3
    )

    observer_position = np.array([
        0.0,
        0.0,
        100.0,
    ])

    # ----------------------------------------------------------
    # Observer moving directly toward target
    # ----------------------------------------------------------

    radial_velocity = np.array([
        10.0,
        0.0,
        0.0,
    ])

    radial_doppler = (
        predict_doppler_hz(
            target_position=target_position,
            target_velocity=target_velocity,
            observer_position=observer_position,
            observer_velocity=radial_velocity,
            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),
        )
    )

    H_radial = (
        doppler_state_jacobian(
            initial_target_position=(
                target_position
            ),
            target_velocity=(
                target_velocity
            ),
            observer_position=(
                observer_position
            ),
            observer_velocity=(
                radial_velocity
            ),
            elapsed_time_s=0.0,
            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),
        )
    )

    # ----------------------------------------------------------
    # Observer moving perpendicular to LOS
    # ----------------------------------------------------------

    transverse_velocity = np.array([
        0.0,
        10.0,
        0.0,
    ])

    transverse_doppler = (
        predict_doppler_hz(
            target_position=target_position,
            target_velocity=target_velocity,
            observer_position=observer_position,
            observer_velocity=(
                transverse_velocity
            ),
            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),
        )
    )

    H_transverse = (
        doppler_state_jacobian(
            initial_target_position=(
                target_position
            ),
            target_velocity=(
                target_velocity
            ),
            observer_position=(
                observer_position
            ),
            observer_velocity=(
                transverse_velocity
            ),
            elapsed_time_s=0.0,
            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),
        )
    )

    radial_position_sensitivity = (
        np.linalg.norm(
            H_radial[
                0,
                :3,
            ]
        )
    )

    transverse_position_sensitivity = (
        np.linalg.norm(
            H_transverse[
                0,
                :3,
            ]
        )
    )

    print()
    print(
        "Radial observer motion"
    )

    print(
        f"  |Doppler|             : "
        f"{abs(radial_doppler):.6f} Hz"
    )

    print(
        f"  Position sensitivity  : "
        f"{radial_position_sensitivity:.8f} Hz/m"
    )

    print()
    print(
        "Transverse observer motion"
    )

    print(
        f"  |Doppler|             : "
        f"{abs(transverse_doppler):.6f} Hz"
    )

    print(
        f"  Position sensitivity  : "
        f"{transverse_position_sensitivity:.8f} Hz/m"
    )

    print()

    if (
        abs(radial_doppler)
        > abs(transverse_doppler)
        and
        radial_position_sensitivity
        < transverse_position_sensitivity
    ):

        print(
            "PASS: large Doppler magnitude does not "
            "imply large position information."
        )

        return True

    print(
        "FAIL: radial/transverse behavior "
        "did not match expectation."
    )

    return False


# ==============================================================
# Multi-UAV / temporal FIM demonstration
# ==============================================================

def demonstrate_fim_accumulation():

    print()
    print("=" * 80)
    print(
        "THREE-UAV FIM ACCUMULATION"
    )
    print("=" * 80)

    target_p0 = np.array([
        0.0,
        0.0,
        100.0,
    ])

    target_velocity = np.array([
        4.0,
        2.0,
        0.2,
    ])

    observer_positions = [
        np.array([
            180.0,
            0.0,
            80.0,
        ]),

        np.array([
            -90.0,
            155.9,
            120.0,
        ]),

        np.array([
            -90.0,
            -155.9,
            140.0,
        ]),
    ]

    observer_velocities = [
        np.array([
            0.0,
            10.0,
            0.0,
        ]),

        np.array([
            -8.66,
            -5.0,
            0.0,
        ]),

        np.array([
            8.66,
            -5.0,
            0.0,
        ]),
    ]

    times = np.linspace(
        0.0,
        5.0,
        11,
    )

    jacobians = []

    print()
    print(
        f"{'Time [s]':>10}"
        f"{'Rank':>8}"
        f"{'logdet(J+epsI)':>20}"
    )

    print(
        "-" * 38
    )

    for t in times:

        for (
            observer_position,
            observer_velocity,
        ) in zip(
            observer_positions,
            observer_velocities,
        ):

            H = (
                doppler_state_jacobian(
                    initial_target_position=(
                        target_p0
                    ),
                    target_velocity=(
                        target_velocity
                    ),
                    observer_position=(
                        observer_position
                        + observer_velocity
                        * t
                    ),
                    observer_velocity=(
                        observer_velocity
                    ),
                    elapsed_time_s=t,
                    carrier_frequency_hz=(
                        CARRIER_FREQUENCY_HZ
                    ),
                )
            )

            jacobians.append(
                H
            )

        J = accumulate_information(
            jacobians=jacobians,
            noise_std_hz=1.0,
        )

        metrics = fim_metrics(
            J
        )

        print(
            f"{t:10.2f}"
            f"{metrics['rank']:8d}"
            f"{metrics['logdet']:20.6f}"
        )

    print()

    metrics = fim_metrics(
        J
    )

    print(
        "Final eigenvalues:"
    )

    print(
        np.array2string(
            metrics[
                "eigenvalues"
            ],
            precision=6,
        )
    )

    print()

    print(
        f"Final rank             : "
        f"{metrics['rank']}"
    )

    print(
        f"Final condition number : "
        f"{metrics['condition_number']:.6e}"
    )

    print(
        f"Final logdet           : "
        f"{metrics['logdet']:.6f}"
    )

    print()

    if metrics[
        "rank"
    ] == 6:

        print(
            "PASS: temporal measurements from "
            "three observers produce full-state information."
        )

        return True

    print(
        "FAIL: accumulated FIM is not full rank."
    )

    return False


# ==============================================================
# Main
# ==============================================================

def main():

    jacobian_pass = (
        validate_jacobian()
    )

    print()

    motion_pass = (
        demonstrate_motion_information()
    )

    print()

    fim_pass = (
        demonstrate_fim_accumulation()
    )

    print()
    print("=" * 80)

    if (
        jacobian_pass
        and motion_pass
        and fim_pass
    ):

        print(
            "PASS: DOPPLER FIM VALIDATION COMPLETE"
        )

    else:

        print(
            "FAIL: ONE OR MORE DOPPLER FIM TESTS FAILED"
        )

    print("=" * 80)


if __name__ == "__main__":
    main()
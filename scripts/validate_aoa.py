from __future__ import annotations

from pathlib import Path

import numpy as np

from rid_localization.config.loader import (
    load_config,
)
from rid_localization.core.state import (
    VehicleState,
)
from rid_localization.sensors.antenna_array import (
    UniformRectangularArray,
)
from rid_localization.sensors.aoa import (
    AoASensor,
)
from rid_localization.sensors.aoa_geometry import (
    direction_to_azimuth_elevation,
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
    / "aoa_validation.yaml"
)


def make_state(
    position,
    roll_deg=0.0,
    pitch_deg=0.0,
    yaw_deg=0.0,
):

    return VehicleState(
        position=np.asarray(
            position,
            dtype=float,
        ),
        velocity=np.zeros(3),
        acceleration=np.zeros(3),

        roll=np.deg2rad(
            roll_deg
        ),

        pitch=np.deg2rad(
            pitch_deg
        ),

        yaw=np.deg2rad(
            yaw_deg
        ),
    )


def angular_error_deg(
    direction_a,
    direction_b,
):

    direction_a = (
        direction_a
        / np.linalg.norm(
            direction_a
        )
    )

    direction_b = (
        direction_b
        / np.linalg.norm(
            direction_b
        )
    )

    cosine = np.clip(
        np.dot(
            direction_a,
            direction_b,
        ),
        -1.0,
        1.0,
    )

    return float(
        np.rad2deg(
            np.arccos(
                cosine
            )
        )
    )


def main():

    config = load_config(
        CONFIG_PATH
    )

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

    array = UniformRectangularArray(
        rows=config["array"]["rows"],
        columns=config["array"]["columns"],
        spacing_m=spacing,
    )

    sensor = AoASensor(
        antenna_array=array,
        carrier_frequency_hz=frequency,
        phase_noise_std_deg=(
            config["sensor"][
                "phase_noise_std_deg"
            ]
        ),
        random_generator=(
            np.random.default_rng(42)
        ),
    )

    estimator = (
        PhaseDirectionEstimator(
            antenna_array=array,
            carrier_frequency_hz=frequency,
        )
    )

    print()
    print("=" * 76)
    print("AoA ARRAY / PHASE VALIDATION")
    print("=" * 76)

    print(
        f"Carrier frequency : "
        f"{frequency / 1e9:.3f} GHz"
    )

    print(
        f"Wavelength        : "
        f"{100.0 * wavelength:.3f} cm"
    )

    print(
        f"Element spacing   : "
        f"{100.0 * spacing:.3f} cm"
    )

    print(
        f"Array             : "
        f"{array.rows} x "
        f"{array.columns}"
    )

    print(
        f"Elements          : "
        f"{array.num_elements}"
    )

    print(
        f"Aperture x        : "
        f"{100.0 * array.aperture_x_m:.3f} cm"
    )

    print(
        f"Aperture y        : "
        f"{100.0 * array.aperture_y_m:.3f} cm"
    )

    # ----------------------------------------------------------
    # IMPORTANT:
    #
    # Because our planar array estimator chooses +z,
    # validation cases are kept in the upper half-space.
    #
    # We also avoid exactly grazing directions in this first
    # test because half-wavelength spacing reaches +/-pi there.
    # ----------------------------------------------------------

    test_cases = [
        (
            "Forward + elevated",
            [100.0, 0.0, 100.0],
        ),
        (
            "Left + elevated",
            [0.0, 100.0, 100.0],
        ),
        (
            "Diagonal elevated",
            [100.0, 100.0, 100.0],
        ),
        (
            "Forward high",
            [100.0, 0.0, 200.0],
        ),
        (
            "General 3-D",
            [120.0, 70.0, 160.0],
        ),
    ]

    receiver = make_state(
        [0.0, 0.0, 0.0]
    )

    tolerance_deg = 1e-6

    all_passed = True

    print()
    print("-" * 76)

    for (
        name,
        transmitter_position
    ) in test_cases:

        transmitter = make_state(
            transmitter_position
        )

        measurement = sensor.measure(
            observer_id="VALIDATION_RX",
            timestamp=0.0,
            tx_state=transmitter,
            rx_state=receiver,
        )

        true_direction = (
            measurement.metadata[
                "true_direction_body"
            ]
        )

        estimated_direction = (
            estimator.estimate_direction(
                measurement.value
            )
        )

        true_az, true_el = (
            direction_to_azimuth_elevation(
                true_direction
            )
        )

        est_az, est_el = (
            direction_to_azimuth_elevation(
                estimated_direction
            )
        )

        error_deg = (
            angular_error_deg(
                true_direction,
                estimated_direction,
            )
        )

        passed = (
            error_deg
            <= tolerance_deg
        )

        all_passed &= passed

        print()
        print(name)

        print(
            "  TX position       :",
            np.asarray(
                transmitter_position
            ),
        )

        print(
            f"  True azimuth      : "
            f"{np.rad2deg(true_az):9.4f} deg"
        )

        print(
            f"  Estimated azimuth : "
            f"{np.rad2deg(est_az):9.4f} deg"
        )

        print(
            f"  True elevation    : "
            f"{np.rad2deg(true_el):9.4f} deg"
        )

        print(
            f"  Estimated elev.   : "
            f"{np.rad2deg(est_el):9.4f} deg"
        )

        print(
            f"  Direction error   : "
            f"{error_deg:.10f} deg"
        )

        print(
            "  Relative phases   :",
            np.round(
                np.rad2deg(
                    measurement.value
                ),
                4,
            ),
            "deg",
        )

        print(
            f"  Result            : "
            f"{'PASS' if passed else 'FAIL'}"
        )

    print()
    print("=" * 76)

    if all_passed:

        print(
            "PASS: ideal phase measurements "
            "recover the incident direction."
        )

    else:

        print(
            "FAIL: at least one AoA validation "
            "case exceeded tolerance."
        )


if __name__ == "__main__":
    main()
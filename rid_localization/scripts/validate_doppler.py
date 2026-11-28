from __future__ import annotations

from pathlib import Path

import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.core.state import VehicleState
from rid_localization.sensors.doppler import (
    DopplerSensor,
)


PROJECT_ROOT = (
    Path(__file__).resolve().parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "doppler_validation.yaml"
)


def make_state(
    position,
    velocity,
):

    return VehicleState(
        position=np.asarray(
            position,
            dtype=float,
        ),
        velocity=np.asarray(
            velocity,
            dtype=float,
        ),
        acceleration=np.zeros(3),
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

    sensor = DopplerSensor(
        carrier_frequency_hz=frequency
    )

    print()
    print("=" * 76)
    print("DOPPLER PHYSICS VALIDATION")
    print("=" * 76)

    print(
        f"Carrier frequency : "
        f"{frequency / 1e9:.3f} GHz"
    )

    print(
        f"Wavelength        : "
        f"{sensor.wavelength_m:.6f} m"
    )

    hz_per_mps = (
        1.0
        / sensor.wavelength_m
    )

    print(
        f"Doppler / m/s     : "
        f"{hz_per_mps:.6f} Hz/(m/s)"
    )

    tests = [
        (
            "TX approaching at 10 m/s",
            [100, 0, 0],
            [-10, 0, 0],
            [0, 0, 0],
            [0, 0, 0],
            10.0 * hz_per_mps,
        ),

        (
            "TX receding at 10 m/s",
            [100, 0, 0],
            [10, 0, 0],
            [0, 0, 0],
            [0, 0, 0],
            -10.0 * hz_per_mps,
        ),

        (
            "Pure tangential motion",
            [100, 0, 0],
            [0, 10, 0],
            [0, 0, 0],
            [0, 0, 0],
            0.0,
        ),

        (
            "Receiver approaches TX",
            [100, 0, 0],
            [0, 0, 0],
            [0, 0, 0],
            [10, 0, 0],
            10.0 * hz_per_mps,
        ),

        (
            "Same velocity",
            [100, 0, 0],
            [10, 3, 0],
            [0, 0, 0],
            [10, 3, 0],
            0.0,
        ),
    ]

    tolerance = 1e-10

    passed_all = True

    for (
        name,
        tx_position,
        tx_velocity,
        rx_position,
        rx_velocity,
        expected,
    ) in tests:

        tx = make_state(
            tx_position,
            tx_velocity,
        )

        rx = make_state(
            rx_position,
            rx_velocity,
        )

        measured = (
            sensor.ideal_doppler_hz(
                tx,
                rx,
            )
        )

        error = abs(
            measured - expected
        )

        passed = (
            error <= tolerance
        )

        passed_all &= passed

        print()
        print(name)

        print(
            f"  Expected : "
            f"{expected:.9f} Hz"
        )

        print(
            f"  Simulated: "
            f"{measured:.9f} Hz"
        )

        print(
            f"  Result   : "
            f"{'PASS' if passed else 'FAIL'}"
        )

    print()
    print("=" * 76)

    if passed_all:

        print(
            "PASS: one-way Doppler model "
            "matches analytical expectations."
        )

    else:

        print(
            "FAIL: Doppler validation failed."
        )


if __name__ == "__main__":
    main()
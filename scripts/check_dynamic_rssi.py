from pathlib import Path

import numpy as np

from rid_localization.config.factory import (
    build_simulation,
)
from rid_localization.config.loader import (
    load_config,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "baseline.yaml"
)


def main():

    config = load_config(
        CONFIG_PATH
    )

    simulation = build_simulation(
        config
    )

    result = simulation.run()

    propagation = (
        simulation
        .rssi_sensor
        .propagation_model
    )

    max_error_db = 0.0

    print()
    print("=" * 65)
    print("DYNAMIC RSSI CONSISTENCY CHECK")
    print("=" * 65)

    for observer_id in result.distances:

        distances = result.distances[
            observer_id
        ]

        measured = result.rssi_dbm[
            observer_id
        ]

        expected = np.array([
            propagation.received_power_at_distance_dbm(
                distance_m=d,
                tx_power_dbm=simulation.tx_power_dbm,
                carrier_frequency_hz=(
                    simulation.carrier_frequency_hz
                ),
            )
            for d in distances
        ])

        error = np.abs(
            measured - expected
        )

        observer_max_error = (
            np.nanmax(error)
        )

        max_error_db = max(
            max_error_db,
            observer_max_error,
        )

        print()
        print(observer_id)

        print(
            f"  Min distance : "
            f"{np.min(distances):.3f} m"
        )

        print(
            f"  Max distance : "
            f"{np.max(distances):.3f} m"
        )

        print(
            f"  Max RSSI error: "
            f"{observer_max_error:.12f} dB"
        )

    print()
    print("-" * 65)

    if max_error_db < 1e-9:

        print(
            "PASS: dynamic RSSI measurements "
            "match the propagation model."
        )

    else:

        print(
            "FAIL: maximum error = "
            f"{max_error_db:.12f} dB"
        )


if __name__ == "__main__":
    main()
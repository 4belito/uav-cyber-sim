from __future__ import annotations

from pathlib import Path

import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.core.state import VehicleState
from rid_localization.propagation.log_distance import (
    LogDistancePropagation,
)
from rid_localization.sensors.rssi import RSSISensor
from rid_localization.visualization.rssi_plots import (
    plot_rssi_vs_distance,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "rssi_validation.yaml"
)


def create_stationary_state(
    position,
) -> VehicleState:

    return VehicleState(
        position=np.asarray(
            position,
            dtype=float,
        ),
        velocity=np.zeros(3),
        acceleration=np.zeros(3),
    )


def main():

    # ==========================================================
    # Configuration
    # ==========================================================

    config = load_config(
        CONFIG_PATH
    )

    radio_config = config["radio"]
    propagation_config = config["propagation"]
    sensor_config = config["sensor"]

    tx_power_dbm = float(
        radio_config["tx_power_dbm"]
    )

    carrier_frequency_hz = float(
        radio_config["carrier_frequency_hz"]
    )

    # ==========================================================
    # Propagation model
    # ==========================================================

    propagation = LogDistancePropagation(
        path_loss_exponent=(
            propagation_config[
                "path_loss_exponent"
            ]
        ),
        reference_distance_m=(
            propagation_config[
                "reference_distance_m"
            ]
        ),
        tx_gain_dbi=(
            propagation_config.get(
                "tx_gain_dbi",
                0.0,
            )
        ),
        rx_gain_dbi=(
            propagation_config.get(
                "rx_gain_dbi",
                0.0,
            )
        ),
    )

    # ==========================================================
    # RSSI sensor
    # ==========================================================

    sensor = RSSISensor(
        propagation_model=propagation,
        measurement_std_db=(
            sensor_config[
                "measurement_std_db"
            ]
        ),
        calibration_bias_db=(
            sensor_config[
                "calibration_bias_db"
            ]
        ),
        sensitivity_dbm=(
            sensor_config.get(
                "sensitivity_dbm"
            )
        ),
        random_generator=(
            np.random.default_rng(42)
        ),
    )

    # ==========================================================
    # Validation geometry
    # ==========================================================

    transmitter = create_stationary_state(
        [0.0, 0.0, 0.0]
    )

    distances_m = np.asarray(
        config["validation"]["distances_m"],
        dtype=float,
    )

    measured_rssi_dbm = []

    # ==========================================================
    # Generate measurements
    # ==========================================================

    print()
    print("=" * 72)
    print("RSSI PROPAGATION VALIDATION")
    print("=" * 72)

    print(
        f"Carrier frequency : "
        f"{carrier_frequency_hz / 1e9:.3f} GHz"
    )

    print(
        f"TX power          : "
        f"{tx_power_dbm:.2f} dBm"
    )

    print(
        f"Path-loss exponent: "
        f"{propagation.path_loss_exponent:.2f}"
    )

    print()

    reference_power = (
        propagation.reference_received_power_dbm(
            tx_power_dbm=tx_power_dbm,
            carrier_frequency_hz=carrier_frequency_hz,
        )
    )

    print(
        f"Received power at "
        f"{propagation.reference_distance_m:.1f} m: "
        f"{reference_power:.3f} dBm"
    )

    print()
    print(
        f"{'Distance [m]':>14}"
        f"{'RSSI [dBm]':>16}"
    )

    print("-" * 30)

    for distance_m in distances_m:

        receiver = create_stationary_state(
            [distance_m, 0.0, 0.0]
        )

        measurement = sensor.measure(
            observer_id="VALIDATION_RX",
            timestamp=0.0,
            tx_state=transmitter,
            rx_state=receiver,
            tx_power_dbm=tx_power_dbm,
            carrier_frequency_hz=carrier_frequency_hz,
        )

        measured_rssi_dbm.append(
            measurement.value
        )

        print(
            f"{distance_m:14.1f}"
            f"{measurement.value:16.3f}"
        )

    measured_rssi_dbm = np.asarray(
        measured_rssi_dbm
    )

    # ==========================================================
    # Fundamental doubling-distance test
    # ==========================================================

    print()
    print("=" * 72)
    print("DOUBLING-DISTANCE CHECK")
    print("=" * 72)

    test_distances = [
        25.0,
        50.0,
        100.0,
        200.0,
    ]

    expected_drop_db = (
        10.0
        * propagation.path_loss_exponent
        * np.log10(2.0)
    )

    print(
        f"Expected loss per doubling: "
        f"{expected_drop_db:.6f} dB"
    )

    print()

    previous_power = None
    previous_distance = None

    max_error_db = 0.0

    for distance_m in test_distances:

        power_dbm = (
            propagation.received_power_at_distance_dbm(
                distance_m=distance_m,
                tx_power_dbm=tx_power_dbm,
                carrier_frequency_hz=carrier_frequency_hz,
            )
        )

        if previous_power is not None:

            measured_drop_db = (
                previous_power
                - power_dbm
            )

            error_db = abs(
                measured_drop_db
                - expected_drop_db
            )

            max_error_db = max(
                max_error_db,
                error_db,
            )

            print(
                f"{previous_distance:6.1f} -> "
                f"{distance_m:6.1f} m : "
                f"{measured_drop_db:.6f} dB"
            )

        previous_power = power_dbm
        previous_distance = distance_m

    print()

    tolerance_db = 1e-9

    if max_error_db <= tolerance_db:

        print(
            "PASS: doubling-distance behavior "
            "matches the analytical model."
        )

    else:

        print(
            "FAIL: doubling-distance error = "
            f"{max_error_db:.12f} dB"
        )

    # ==========================================================
    # Plot
    # ==========================================================

    plot_rssi_vs_distance(
        distances_m=distances_m,
        rssi_dbm=measured_rssi_dbm,
    )


if __name__ == "__main__":
    main()
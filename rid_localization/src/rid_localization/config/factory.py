from __future__ import annotations

import numpy as np

from rid_localization.core.simulation import Simulation
from rid_localization.propagation.log_distance import (
    LogDistancePropagation,
)
from rid_localization.sensors.rssi import RSSISensor
from rid_localization.trajectories.base import Trajectory
from rid_localization.trajectories.circular import (
    CircularTrajectory,
)
from rid_localization.trajectories.linear import (
    LinearTrajectory,
)
from rid_localization.trajectories.stationary import (
    StationaryTrajectory,
)
from rid_localization.vehicles.vehicle import Vehicle


def build_trajectory(config: dict) -> Trajectory:

    if "type" not in config:
        raise ValueError(
            "Trajectory configuration requires a 'type'."
        )

    trajectory_type = str(
        config["type"]
    ).lower()

    if trajectory_type == "stationary":

        return StationaryTrajectory(
            position=config["position_m"],
            yaw=np.deg2rad(
                config.get(
                    "yaw_deg",
                    0.0,
                )
            ),
        )

    if trajectory_type == "linear":

        return LinearTrajectory(
            initial_position=config[
                "initial_position_m"
            ],
            velocity=config[
                "velocity_mps"
            ],
        )

    if trajectory_type == "circular":

        return CircularTrajectory(
            center=config["center_m"],
            radius=config["radius_m"],
            speed=config["speed_mps"],
            initial_angle=np.deg2rad(
                config.get(
                    "initial_angle_deg",
                    0.0,
                )
            ),
            clockwise=config.get(
                "clockwise",
                False,
            ),
        )

    raise ValueError(
        f"Unknown trajectory type: "
        f"{trajectory_type}"
    )


def build_vehicle(config: dict) -> Vehicle:

    if "id" not in config:
        raise ValueError(
            "Vehicle configuration requires an 'id'."
        )

    if "trajectory" not in config:
        raise ValueError(
            f"Vehicle {config['id']} requires "
            "a trajectory configuration."
        )

    return Vehicle(
        vehicle_id=config["id"],
        trajectory=build_trajectory(
            config["trajectory"]
        ),
    )


def build_propagation_model(config: dict):

    propagation_config = config[
        "propagation"
    ]

    propagation_type = str(
        propagation_config["type"]
    ).lower()

    if propagation_type == "log_distance":

        return LogDistancePropagation(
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

    raise ValueError(
        f"Unknown propagation model: "
        f"{propagation_type}"
    )


def build_rssi_sensor(
    config: dict,
) -> RSSISensor | None:

    sensor_config = (
        config
        .get("sensors", {})
        .get("rssi", {})
    )

    if not sensor_config.get(
        "enabled",
        False,
    ):
        return None

    propagation_model = (
        build_propagation_model(
            config
        )
    )

    # Fixed seed for now so future noisy experiments
    # remain reproducible.
    # rng = np.random.default_rng(42)
    random_seed = (
        config
        .get("simulation", {})
        .get("random_seed", None)
    )

    rng = np.random.default_rng(
        random_seed
    )

    return RSSISensor(
        propagation_model=propagation_model,
        measurement_std_db=(
            sensor_config.get(
                "measurement_std_db",
                0.0,
            )
        ),
        calibration_bias_db=(
            sensor_config.get(
                "calibration_bias_db",
                0.0,
            )
        ),
        sensitivity_dbm=(
            sensor_config.get(
                "sensitivity_dbm"
            )
        ),
        random_generator=rng,
    )


def build_simulation(config: dict) -> Simulation:

    simulation_config = config[
        "simulation"
    ]

    spoofer = build_vehicle(
        config["spoofer"]
    )

    observers = [
        build_vehicle(observer_config)
        for observer_config
        in config["observers"]
    ]

    if len(observers) == 0:
        raise ValueError(
            "At least one observer is required."
        )

    rssi_sensor = build_rssi_sensor(
        config
    )

    radio_config = config.get(
        "radio",
        {},
    )

    return Simulation(
        spoofer=spoofer,
        observers=observers,
        duration=(
            simulation_config[
                "duration_s"
            ]
        ),
        dt=(
            simulation_config[
                "dt_s"
            ]
        ),
        rssi_sensor=rssi_sensor,
        tx_power_dbm=(
            radio_config.get(
                "tx_power_dbm"
            )
        ),
        carrier_frequency_hz=(
            radio_config.get(
                "carrier_frequency_hz"
            )
        ),
    )
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from rid_localization.core.clock import SimulationClock
from rid_localization.core.state import WorldState
from rid_localization.sensors.rssi import RSSISensor
from rid_localization.vehicles.vehicle import Vehicle


@dataclass
class SimulationResult:
    """
    Time histories produced by one simulation.
    """

    time: np.ndarray

    spoofer_positions: np.ndarray
    spoofer_velocities: np.ndarray

    observer_positions: dict[str, np.ndarray]
    observer_velocities: dict[str, np.ndarray]

    # Physical transmitter-receiver distance.
    distances: dict[str, np.ndarray] = field(
        default_factory=dict
    )

    # RSSI measurements.
    # Invalid/missing measurements are represented by NaN.
    rssi_dbm: dict[str, np.ndarray] = field(
        default_factory=dict
    )


class Simulation:

    def __init__(
        self,
        spoofer: Vehicle,
        observers: list[Vehicle],
        duration: float,
        dt: float,
        rssi_sensor: RSSISensor | None = None,
        tx_power_dbm: float | None = None,
        carrier_frequency_hz: float | None = None,
    ):
        self.spoofer = spoofer
        self.observers = observers

        self.clock = SimulationClock(
            duration=duration,
            dt=dt,
        )

        self.rssi_sensor = rssi_sensor
        self.tx_power_dbm = tx_power_dbm
        self.carrier_frequency_hz = (
            carrier_frequency_hz
        )

        observer_ids = [
            observer.vehicle_id
            for observer in observers
        ]

        if len(observer_ids) != len(set(observer_ids)):
            raise ValueError(
                "Observer vehicle IDs must be unique."
            )

        if self.rssi_sensor is not None:

            if self.tx_power_dbm is None:
                raise ValueError(
                    "tx_power_dbm is required when "
                    "RSSI sensing is enabled."
                )

            if self.carrier_frequency_hz is None:
                raise ValueError(
                    "carrier_frequency_hz is required "
                    "when RSSI sensing is enabled."
                )

    def get_world_state(self) -> WorldState:

        return WorldState(
            time=self.clock.time,
            spoofer=self.spoofer.state.copy(),
            observers={
                observer.vehicle_id:
                    observer.state.copy()
                for observer in self.observers
            },
        )

    def run(self) -> SimulationResult:

        self.clock.reset()

        time_history = []

        spoofer_positions = []
        spoofer_velocities = []

        observer_positions = {
            observer.vehicle_id: []
            for observer in self.observers
        }

        observer_velocities = {
            observer.vehicle_id: []
            for observer in self.observers
        }

        distances = {
            observer.vehicle_id: []
            for observer in self.observers
        }

        rssi_dbm = {
            observer.vehicle_id: []
            for observer in self.observers
        }

        while self.clock.running:

            t = self.clock.time

            # ==================================================
            # 1. Update ground-truth physical world
            # ==================================================

            self.spoofer.update(t)

            for observer in self.observers:
                observer.update(t)

            world = self.get_world_state()

            # ==================================================
            # 2. Record ground truth
            # ==================================================

            time_history.append(t)

            spoofer_positions.append(
                world.spoofer.position.copy()
            )

            spoofer_velocities.append(
                world.spoofer.velocity.copy()
            )

            for observer_id, state in world.observers.items():

                observer_positions[
                    observer_id
                ].append(
                    state.position.copy()
                )

                observer_velocities[
                    observer_id
                ].append(
                    state.velocity.copy()
                )

            # ==================================================
            # 3. Generate RF measurements
            # ==================================================

            for observer in self.observers:

                observer_id = observer.vehicle_id

                observer_state = (
                    world.observers[observer_id]
                )

                distance_m = float(
                    np.linalg.norm(
                        observer_state.position
                        - world.spoofer.position
                    )
                )

                distances[
                    observer_id
                ].append(
                    distance_m
                )

                if self.rssi_sensor is None:

                    rssi_dbm[
                        observer_id
                    ].append(
                        np.nan
                    )

                    continue

                measurement = (
                    self.rssi_sensor.measure(
                        observer_id=observer_id,
                        timestamp=t,
                        tx_state=world.spoofer,
                        rx_state=observer_state,
                        tx_power_dbm=(
                            self.tx_power_dbm
                        ),
                        carrier_frequency_hz=(
                            self.carrier_frequency_hz
                        ),
                    )
                )

                if measurement.valid:

                    rssi_dbm[
                        observer_id
                    ].append(
                        measurement.value
                    )

                else:

                    rssi_dbm[
                        observer_id
                    ].append(
                        np.nan
                    )

            # ==================================================
            # 4. Advance simulation
            # ==================================================

            self.clock.step()

        return SimulationResult(
            time=np.asarray(
                time_history
            ),
            spoofer_positions=np.asarray(
                spoofer_positions
            ),
            spoofer_velocities=np.asarray(
                spoofer_velocities
            ),
            observer_positions={
                key: np.asarray(value)
                for key, value
                in observer_positions.items()
            },
            observer_velocities={
                key: np.asarray(value)
                for key, value
                in observer_velocities.items()
            },
            distances={
                key: np.asarray(value)
                for key, value
                in distances.items()
            },
            rssi_dbm={
                key: np.asarray(value)
                for key, value
                in rssi_dbm.items()
            },
        )
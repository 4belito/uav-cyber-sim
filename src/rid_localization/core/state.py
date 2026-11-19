from __future__ import annotations

from dataclasses import dataclass
import numpy as np


def _vec3(value) -> np.ndarray:
    """Convert input to a 3-element float NumPy array."""
    array = np.asarray(value, dtype=float)

    if array.shape != (3,):
        raise ValueError(
            f"Expected a 3-element vector, got shape {array.shape}"
        )

    return array


@dataclass
class VehicleState:
    """
    Complete kinematic state of one vehicle.

    Coordinate convention:
        x: East  [m]
        y: North [m]
        z: Up    [m]

    Angles:
        roll, pitch, yaw [rad]
    """

    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray

    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def __post_init__(self):
        self.position = _vec3(self.position)
        self.velocity = _vec3(self.velocity)
        self.acceleration = _vec3(self.acceleration)

        self.roll = float(self.roll)
        self.pitch = float(self.pitch)
        self.yaw = float(self.yaw)

    @property
    def speed(self) -> float:
        return float(np.linalg.norm(self.velocity))

    def copy(self) -> "VehicleState":
        return VehicleState(
            position=self.position.copy(),
            velocity=self.velocity.copy(),
            acceleration=self.acceleration.copy(),
            roll=self.roll,
            pitch=self.pitch,
            yaw=self.yaw,
        )


@dataclass
class WorldState:
    """
    Ground-truth state of the entire simulated world at one instant.
    """

    time: float
    spoofer: VehicleState
    observers: dict[str, VehicleState]

    def copy(self) -> "WorldState":
        return WorldState(
            time=float(self.time),
            spoofer=self.spoofer.copy(),
            observers={
                name: state.copy()
                for name, state in self.observers.items()
            },
        )
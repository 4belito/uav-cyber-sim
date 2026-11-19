from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class PointMassState:
    """
    3-D double-integrator state.

    position : [x, y, z] [m]
    velocity : [vx, vy, vz] [m/s]
    """

    position: np.ndarray
    velocity: np.ndarray

    def __post_init__(self):

        self.position = np.asarray(
            self.position,
            dtype=float,
        )

        self.velocity = np.asarray(
            self.velocity,
            dtype=float,
        )

        if self.position.shape != (3,):
            raise ValueError(
                "position must have shape (3,)"
            )

        if self.velocity.shape != (3,):
            raise ValueError(
                "velocity must have shape (3,)"
            )

    def copy(self) -> "PointMassState":

        return PointMassState(
            position=self.position.copy(),
            velocity=self.velocity.copy(),
        )


class PointMassModel:
    """
    3-D double-integrator model:

        p_dot = v
        v_dot = a

    Control:
        a = [ax, ay, az]

    For the first trajectory-planning implementation,
    acceleration is the optimization control variable.
    """

    def __init__(
        self,
        max_acceleration_mps2: float,
        max_speed_mps: float,
    ):

        self.max_acceleration = float(
            max_acceleration_mps2
        )

        self.max_speed = float(
            max_speed_mps
        )

        if self.max_acceleration <= 0.0:
            raise ValueError(
                "max_acceleration_mps2 must be positive."
            )

        if self.max_speed <= 0.0:
            raise ValueError(
                "max_speed_mps must be positive."
            )

    # ----------------------------------------------------------
    # Continuous dynamics
    # ----------------------------------------------------------

    @staticmethod
    def derivative(
        state: PointMassState,
        acceleration: np.ndarray,
    ) -> np.ndarray:

        acceleration = np.asarray(
            acceleration,
            dtype=float,
        )

        if acceleration.shape != (3,):
            raise ValueError(
                "acceleration must have shape (3,)"
            )

        return np.concatenate([
            state.velocity,
            acceleration,
        ])

    # ----------------------------------------------------------
    # Exact discrete propagation for constant acceleration
    # ----------------------------------------------------------

    def step(
        self,
        state: PointMassState,
        acceleration: np.ndarray,
        dt: float,
    ) -> PointMassState:

        acceleration = np.asarray(
            acceleration,
            dtype=float,
        )

        dt = float(dt)

        if dt <= 0.0:
            raise ValueError(
                "dt must be positive."
            )

        if acceleration.shape != (3,):
            raise ValueError(
                "acceleration must have shape (3,)"
            )

        acceleration = np.clip(
            acceleration,
            -self.max_acceleration,
            self.max_acceleration,
        )

        position_next = (
            state.position
            + state.velocity * dt
            + 0.5 * acceleration * dt**2
        )

        velocity_next = (
            state.velocity
            + acceleration * dt
        )

        velocity_next = (
            state.velocity
            + acceleration * dt
        )

        return PointMassState(
            position=position_next,
            velocity=velocity_next,
        )

    # ----------------------------------------------------------
    # Bounds
    # ----------------------------------------------------------

    def clip_acceleration(
        self,
        acceleration: np.ndarray,
    ) -> np.ndarray:

        acceleration = np.asarray(
            acceleration,
            dtype=float,
        )

        magnitude = np.linalg.norm(
            acceleration
        )

        if magnitude <= self.max_acceleration:
            return acceleration.copy()

        return (
            acceleration
            * self.max_acceleration
            / magnitude
        )

    def clip_velocity(
        self,
        velocity: np.ndarray,
    ) -> np.ndarray:

        velocity = np.asarray(
            velocity,
            dtype=float,
        )

        speed = np.linalg.norm(
            velocity
        )

        if speed <= self.max_speed:
            return velocity.copy()

        return (
            velocity
            * self.max_speed
            / speed
        )


def rollout_point_mass(
    model: PointMassModel,
    initial_state: PointMassState,
    accelerations: np.ndarray,
    dt: float,
):
    """
    Propagate one UAV through a piecewise-constant
    acceleration sequence.

    Parameters
    ----------
    accelerations:
        Shape (K, 3).

    Returns
    -------
    positions:
        Shape (K+1, 3).

    velocities:
        Shape (K+1, 3).
    """

    accelerations = np.asarray(
        accelerations,
        dtype=float,
    )

    if (
        accelerations.ndim != 2
        or accelerations.shape[1] != 3
    ):
        raise ValueError(
            "accelerations must have shape (K, 3)"
        )

    num_steps = accelerations.shape[0]

    positions = np.zeros(
        (
            num_steps + 1,
            3,
        )
    )

    velocities = np.zeros(
        (
            num_steps + 1,
            3,
        )
    )

    state = initial_state.copy()

    positions[0] = state.position
    velocities[0] = state.velocity

    for k in range(
        num_steps
    ):

        state = model.step(
            state=state,
            acceleration=accelerations[k],
            dt=dt,
        )

        positions[k + 1] = (
            state.position
        )

        velocities[k + 1] = (
            state.velocity
        )

    return (
        positions,
        velocities,
    )
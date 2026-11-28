from __future__ import annotations

import numpy as np


SPEED_OF_LIGHT_MPS = 299_792_458.0


def wrap_phase_rad(
    phase_rad,
):
    """
    Wrap phase to [-pi, pi).
    """

    return (
        np.asarray(phase_rad)
        + np.pi
    ) % (
        2.0 * np.pi
    ) - np.pi


class UniformRectangularArray:
    """
    Uniform rectangular antenna array in the body x-y plane.

    The array is centered around the body-frame origin.

    Parameters
    ----------
    rows:
        Number of elements along body y.

    columns:
        Number of elements along body x.

    spacing_m:
        Adjacent-element spacing [m].
    """

    def __init__(
        self,
        rows: int,
        columns: int,
        spacing_m: float,
    ):
        self.rows = int(rows)
        self.columns = int(columns)
        self.spacing_m = float(
            spacing_m
        )

        if self.rows < 2:
            raise ValueError(
                "rows must be at least 2"
            )

        if self.columns < 2:
            raise ValueError(
                "columns must be at least 2"
            )

        if self.spacing_m <= 0:
            raise ValueError(
                "spacing_m must be positive"
            )

        self.element_positions = (
            self._build_element_positions()
        )

    def _build_element_positions(
        self,
    ) -> np.ndarray:
        """
        Return Mx3 body-frame antenna coordinates.
        """

        x = (
            np.arange(self.columns)
            - (self.columns - 1) / 2.0
        ) * self.spacing_m

        y = (
            np.arange(self.rows)
            - (self.rows - 1) / 2.0
        ) * self.spacing_m

        positions = []

        for y_value in y:
            for x_value in x:

                positions.append([
                    x_value,
                    y_value,
                    0.0,
                ])

        return np.asarray(
            positions,
            dtype=float,
        )

    @property
    def num_elements(self) -> int:
        return len(
            self.element_positions
        )

    @property
    def aperture_x_m(self) -> float:
        return (
            (self.columns - 1)
            * self.spacing_m
        )

    @property
    def aperture_y_m(self) -> float:
        return (
            (self.rows - 1)
            * self.spacing_m
        )

    @staticmethod
    def wavelength_m(
        carrier_frequency_hz: float,
    ) -> float:

        carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        if carrier_frequency_hz <= 0:
            raise ValueError(
                "carrier_frequency_hz must be positive"
            )

        return (
            SPEED_OF_LIGHT_MPS
            / carrier_frequency_hz
        )

    def ideal_relative_phases(
        self,
        direction_body: np.ndarray,
        carrier_frequency_hz: float,
    ) -> np.ndarray:
        """
        Generate ideal relative element phases.

        direction_body is a unit vector pointing from
        receiver toward transmitter.

        We use:

            phase_m = k * r_m^T u

        where:

            k = 2*pi/lambda

        The phase reference is the first array element.

        Returned phases are wrapped to [-pi, pi).
        """

        direction_body = np.asarray(
            direction_body,
            dtype=float,
        )

        if direction_body.shape != (3,):
            raise ValueError(
                "direction_body must be a 3-vector"
            )

        norm = np.linalg.norm(
            direction_body
        )

        if norm <= 0:
            raise ValueError(
                "direction_body cannot be zero"
            )

        direction_body = (
            direction_body / norm
        )

        wavelength = self.wavelength_m(
            carrier_frequency_hz
        )

        k = (
            2.0
            * np.pi
            / wavelength
        )

        phases = (
            k
            * self.element_positions
            @ direction_body
        )

        # First element is the phase reference.
        phases = (
            phases - phases[0]
        )

        return wrap_phase_rad(
            phases
        )
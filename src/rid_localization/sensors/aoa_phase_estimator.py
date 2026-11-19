from __future__ import annotations

import numpy as np

from rid_localization.sensors.antenna_array import (
    UniformRectangularArray,
    wrap_phase_rad,
)

def circular_mean_rad(
    angles: np.ndarray,
) -> float:
    """
    Circular mean of wrapped phase angles.
    """

    angles = np.asarray(
        angles,
        dtype=float,
    )

    return float(
        np.arctan2(
            np.mean(np.sin(angles)),
            np.mean(np.cos(angles)),
        )
    )

class PhaseDirectionEstimator:
    """
    Estimate body-frame incident direction from the spatial
    phase progression of a uniform rectangular array.

    Assumptions
    -----------
    - Uniform rectangular array.
    - Array lies in body x-y plane.
    - Uniform element spacing.
    - Element spacing <= lambda / 2.
    - Far-field plane-wave model.
    - Transmitter is in the +z array half-space.

    The estimator uses adjacent-element phase differences
    rather than phases relative to one reference element.
    This avoids unnecessary 2*pi ambiguity across the full
    array aperture.
    """

    def __init__(
        self,
        antenna_array: UniformRectangularArray,
        carrier_frequency_hz: float,
    ):
        self.array = antenna_array

        self.carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        self.wavelength_m = (
            self.array.wavelength_m(
                self.carrier_frequency_hz
            )
        )

        if (
            self.array.spacing_m
            > self.wavelength_m / 2.0
            + 1e-12
        ):
            raise ValueError(
                "This estimator requires antenna spacing "
                "<= lambda/2 to avoid adjacent-element "
                "spatial aliasing."
            )

    def estimate_direction(
        self,
        relative_phases_rad: np.ndarray,
    ) -> np.ndarray:
        """
        Estimate body-frame unit direction [ux, uy, uz].

        Phase differences between adjacent elements provide
        estimates of ux and uy.

        uz is reconstructed from the unit-vector constraint
        and the +z half-space assumption.
        """

        phases = np.asarray(
            relative_phases_rad,
            dtype=float,
        )

        expected_elements = (
            self.array.rows
            * self.array.columns
        )

        if phases.shape != (
            expected_elements,
        ):
            raise ValueError(
                "Phase count does not match "
                "array dimensions."
            )

        # Reshape according to the element ordering used by
        # UniformRectangularArray:
        #
        # for y in rows:
        #     for x in columns
        #
        # Therefore:
        #
        # phase_grid[row, column]
        #
        phase_grid = phases.reshape(
            self.array.rows,
            self.array.columns,
        )

        # ------------------------------------------------------
        # Horizontal adjacent phase differences
        # ------------------------------------------------------

        delta_phase_x = wrap_phase_rad(
            phase_grid[:, 1:]
            - phase_grid[:, :-1]
        )

        # ------------------------------------------------------
        # Vertical adjacent phase differences
        # ------------------------------------------------------

        delta_phase_y = wrap_phase_rad(
            phase_grid[1:, :]
            - phase_grid[:-1, :]
        )

        # ------------------------------------------------------
        # Average all available adjacent pairs
        #
        # In the ideal case these are identical.
        # Under phase noise, averaging gives some redundancy.
        # ------------------------------------------------------

        mean_delta_phase_x = (
            circular_mean_rad(
                delta_phase_x.ravel()
            )
        )

        mean_delta_phase_y = (
            circular_mean_rad(
                delta_phase_y.ravel()
            )
        )

        # ------------------------------------------------------
        # Convert spatial phase progression to direction cosine
        #
        # delta_phi =
        #
        #     (2*pi/lambda) * d * u
        #
        # therefore
        #
        # u =
        #
        #     delta_phi * lambda / (2*pi*d)
        # ------------------------------------------------------

        scale = (
            self.wavelength_m
            / (
                2.0
                * np.pi
                * self.array.spacing_m
            )
        )

        ux = (
            mean_delta_phase_x
            * scale
        )

        uy = (
            mean_delta_phase_y
            * scale
        )

        horizontal_squared = (
            ux**2
            + uy**2
        )

        # ------------------------------------------------------
        # Physical consistency
        # ------------------------------------------------------

        if horizontal_squared > 1.0:

            if (
                horizontal_squared
                <= 1.0 + 1e-10
            ):

                horizontal_squared = 1.0

            else:

                raise ValueError(
                    "Estimated direction is physically "
                    "inconsistent: ux^2 + uy^2 > 1. "
                    "This may result from phase noise, "
                    "spatial aliasing, or model mismatch."
                )

        # ------------------------------------------------------
        # Planar-array half-space assumption
        # ------------------------------------------------------

        uz = np.sqrt(
            max(
                0.0,
                1.0
                - horizontal_squared,
            )
        )

        direction = np.array([
            ux,
            uy,
            uz,
        ])

        norm = np.linalg.norm(
            direction
        )

        if norm <= 0:
            raise ValueError(
                "Estimated direction has zero norm."
            )

        return (
            direction / norm
        )
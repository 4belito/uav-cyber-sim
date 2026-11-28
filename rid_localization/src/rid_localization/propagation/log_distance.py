from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.propagation.base import PropagationModel


SPEED_OF_LIGHT_MPS = 299_792_458.0


class LogDistancePropagation(PropagationModel):
    """
    Log-distance path-loss propagation model.

    The received power is

        Pr(d) = Pr(d0) - 10*n*log10(d/d0)

    where Pr(d0) is calculated from free-space path loss
    at the reference distance.

    Parameters
    ----------
    path_loss_exponent:
        Path-loss exponent n.

        Typical ideal free-space behavior:
            n = 2

        Larger values represent more severe attenuation.

    reference_distance_m:
        Reference distance d0 [m].

    tx_gain_dbi:
        Transmitter antenna gain [dBi].

    rx_gain_dbi:
        Receiver antenna gain [dBi].
    """

    def __init__(
        self,
        path_loss_exponent: float = 2.0,
        reference_distance_m: float = 1.0,
        tx_gain_dbi: float = 0.0,
        rx_gain_dbi: float = 0.0,
    ):
        self.path_loss_exponent = float(
            path_loss_exponent
        )

        self.reference_distance_m = float(
            reference_distance_m
        )

        self.tx_gain_dbi = float(tx_gain_dbi)
        self.rx_gain_dbi = float(rx_gain_dbi)

        if self.path_loss_exponent <= 0:
            raise ValueError(
                "path_loss_exponent must be positive"
            )

        if self.reference_distance_m <= 0:
            raise ValueError(
                "reference_distance_m must be positive"
            )

    @staticmethod
    def free_space_path_loss_db(
        distance_m: float,
        carrier_frequency_hz: float,
    ) -> float:
        """
        Calculate free-space path loss [dB].

        FSPL = 20 log10(4*pi*d/lambda)
        """

        distance_m = float(distance_m)
        carrier_frequency_hz = float(
            carrier_frequency_hz
        )

        if distance_m <= 0:
            raise ValueError(
                "distance_m must be positive"
            )

        if carrier_frequency_hz <= 0:
            raise ValueError(
                "carrier_frequency_hz must be positive"
            )

        wavelength_m = (
            SPEED_OF_LIGHT_MPS
            / carrier_frequency_hz
        )

        return float(
            20.0
            * np.log10(
                4.0
                * np.pi
                * distance_m
                / wavelength_m
            )
        )

    def reference_received_power_dbm(
        self,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ) -> float:
        """
        Calculate received power at reference distance d0.
        """

        fspl_db = self.free_space_path_loss_db(
            distance_m=self.reference_distance_m,
            carrier_frequency_hz=carrier_frequency_hz,
        )

        return (
            float(tx_power_dbm)
            + self.tx_gain_dbi
            + self.rx_gain_dbi
            - fspl_db
        )

    def received_power_at_distance_dbm(
        self,
        distance_m: float,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ) -> float:
        """
        Calculate received power directly from separation distance.

        This helper is particularly useful for validation.
        """

        distance_m = float(distance_m)

        if distance_m <= 0:
            raise ValueError(
                "distance_m must be positive"
            )

        d0 = self.reference_distance_m

        # The log-distance model is defined relative to d0.
        # For this simulator, clamp distances below d0 to d0.
        effective_distance_m = max(
            distance_m,
            d0,
        )

        reference_power_dbm = (
            self.reference_received_power_dbm(
                tx_power_dbm=tx_power_dbm,
                carrier_frequency_hz=carrier_frequency_hz,
            )
        )

        additional_loss_db = (
            10.0
            * self.path_loss_exponent
            * np.log10(
                effective_distance_m / d0
            )
        )

        return float(
            reference_power_dbm
            - additional_loss_db
        )

    def received_power_dbm(
        self,
        tx_state: VehicleState,
        rx_state: VehicleState,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ) -> float:
        """
        Calculate received power from vehicle geometry.
        """

        displacement = (
            rx_state.position
            - tx_state.position
        )

        distance_m = float(
            np.linalg.norm(displacement)
        )

        return self.received_power_at_distance_dbm(
            distance_m=distance_m,
            tx_power_dbm=tx_power_dbm,
            carrier_frequency_hz=carrier_frequency_hz,
        )
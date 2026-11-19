from __future__ import annotations

from abc import ABC, abstractmethod

from rid_localization.core.state import VehicleState


class PropagationModel(ABC):
    """
    Base interface for radio propagation models.

    A propagation model converts transmitter/receiver geometry
    and transmitter properties into received physical power.
    """

    @abstractmethod
    def received_power_dbm(
        self,
        tx_state: VehicleState,
        rx_state: VehicleState,
        tx_power_dbm: float,
        carrier_frequency_hz: float,
    ) -> float:
        """
        Calculate received power at the receiver [dBm].
        """
        raise NotImplementedError
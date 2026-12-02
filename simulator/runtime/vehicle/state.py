"""Thread-safe cache of the latest MAVLink messages and derived vehicle state."""

from __future__ import annotations

import queue
import threading
from collections import defaultdict
from typing import TYPE_CHECKING, cast

if TYPE_CHECKING:
    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.helpers.connections.mavlink.customtypes.vehicle_state import (
        VehicleStateP,
    )

# Message types carrying `time_boot_ms` — the autopilot's boot clock, which runs
# at SITL `speedup`. Ordered most-frequent-first.
_SIM_CLOCK_TYPES = ("GLOBAL_POSITION_INT", "ATTITUDE", "SYSTEM_TIME")

# `DEBUG_VECT` name of the launch-epoch report a vehicle's logic sends its GCSs
# (`MAVLinkManager.report_sim_epoch`); `time_usec` carries the epoch.
SIM_EPOCH_NAME = "SIM_EPOCH"


class VehicleState:
    """Thread-safe cache of the latest MAVLink messages and derived vehicle state."""

    def __init__(self) -> None:
        self._lock: threading.Lock = threading.Lock()

        # Latest telemetry message per MAVLink type
        self.messages: dict[str, mavlink.MAVLink_message] = {}
        # Sim clock (s) of the first timestamped message: see `sim_elapsed_s`.
        self._sim_epoch_s: float | None = None
        # TODO: Check if queues is being used
        # Transactional message queues (MISSION_REQUEST, COMMAND_ACK, etc.)
        self.queues: defaultdict[str, queue.Queue[mavlink.MAVLink_message]] = (
            defaultdict(queue.Queue)
        )

    def update(self, msg: mavlink.MAVLink_message) -> None:
        """
        Store a received MAVLink message.

        The message is both:
        - cached as the latest telemetry message of its type
        - pushed into the transactional queue for that message type

        A `DEBUG_VECT` `SIM_EPOCH` (sent by the vehicle's logic to its GCSs) sets
        the launch epoch, overriding the first-heard guess: a GCS starts
        listening seconds after the logic, so its own first message is late.
        """
        msg_type: str = msg.get_type()
        with self._lock:
            self.messages[msg_type] = msg
            if msg_type == "DEBUG_VECT" and getattr(msg, "name", "") == SIM_EPOCH_NAME:
                self._sim_epoch_s = float(getattr(msg, "time_usec", 0)) / 1e6
            elif self._sim_epoch_s is None and msg_type in _SIM_CLOCK_TYPES:
                boot_ms = getattr(msg, "time_boot_ms", None)
                if boot_ms is not None:
                    self._sim_epoch_s = float(boot_ms) / 1000.0

        self.queues[msg_type].put(msg)

    def get(self, msg_type: str) -> mavlink.MAVLink_message | None:
        """
        Return the latest cached message of a given MAVLink type.

        This is typically used for telemetry polling.
        """
        with self._lock:
            return self.messages.get(msg_type)

    def sim_time_s(self) -> float | None:
        """
        Return the vehicle's sim clock in seconds, or `None` if no timestamped
        message has arrived yet.

        It advances at SITL `speedup` (and slows with the sim if the host can't
        keep up), so timing measured against it tracks mission progress rather
        than the wall clock. Use it for durations (differences). Its absolute
        value is not "time since launch": headless SITL starts it near 0 at boot,
        but under Gazebo it is Gazebo's simulation time, which can be large. For
        a launch-relative time use `sim_elapsed_s`.
        """
        for msg_type in _SIM_CLOCK_TYPES:
            boot_ms = getattr(self.get(msg_type), "time_boot_ms", None)
            if boot_ms is not None:
                return float(boot_ms) / 1000.0
        return None

    def sim_epoch_s(self) -> float | None:
        """
        Return the sim clock (s) of this vehicle's first timestamped message.

        The launch epoch `sim_elapsed_s` counts from. `MAVLinkManager` logs it
        once (a `sim_epoch` record) so analysis can read it back exactly
        (`log_reader.read_sim_epoch`). `None` until that first message arrives.
        """
        with self._lock:
            return self._sim_epoch_s

    def sim_elapsed_s(self) -> float | None:
        """
        Return sim seconds since this vehicle's first timestamped message.

        Unlike `sim_time_s`, it starts near 0 when logic first hears the vehicle,
        whichever visualizer drives the clock, so it can express "t seconds after
        launch" (e.g. a common start time shared by several vehicles). `None`
        until the first timestamped message arrives. On a GCS the epoch comes
        from the logic's `SIM_EPOCH` report, so both count from the same instant.
        """
        now = self.sim_time_s()
        epoch = self.sim_epoch_s()
        if now is None or epoch is None:
            return None
        return now - epoch

    def wait_for(
        self,
        msg_type: str,
        timeout: float | None = None,
    ) -> mavlink.MAVLink_message | None:
        """Wait for the next message of a given MAVLink type."""
        try:
            return self.queues[msg_type].get(timeout=timeout)
        except queue.Empty:
            return None

    @staticmethod
    def create() -> VehicleStateP:
        """Create a typed VehicleState."""
        return cast("VehicleStateP", VehicleState())

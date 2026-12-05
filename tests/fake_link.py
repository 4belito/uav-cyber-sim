"""Minimal stand-ins for a bound MAVLink link, to drive plan steps in tests."""

from __future__ import annotations

from typing import TYPE_CHECKING, cast

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.helpers.coordinates import GRA

if TYPE_CHECKING:
    from simulator.planner.step import Step
    from simulator.runtime.vehicle.mav_manager import MAVLinkManager

ORIGIN = GRA(-35.3632621, 149.1652374, 584.0)


class _Capture:
    """File-like sink that keeps every packed message."""

    def __init__(self) -> None:
        self.data: list[bytes] = []

    def write(self, b: bytes) -> None:
        self.data.append(bytes(b))


class FakeConn:
    """Connection with a real MAVLink encoder writing into a capture buffer."""

    def __init__(self) -> None:
        self.sink = _Capture()
        self.mav = mavlink.MAVLink(self.sink, srcSystem=255, srcComponent=190)
        self.target_system = 1
        self.target_component = 1


class FakeState:
    """Latest-message cache with settable messages."""

    def __init__(self) -> None:
        self.msgs: dict[str, mavlink.MAVLink_message] = {}
        self.elapsed_s: float | None = None

    def get(self, msg_type: str) -> mavlink.MAVLink_message | None:
        """Return the latest message of `msg_type`, if any."""
        return self.msgs.get(msg_type)

    def sim_elapsed_s(self) -> float | None:
        """Return the settable launch-relative sim time."""
        return self.elapsed_s


class FakeLogger:
    """Data logger stand-in carrying only the sysid."""

    sysid = 1


class FakeManager:
    """Just enough of `MAVLinkManager` for `Step.exec_fn` / `check_fn`."""

    def __init__(self) -> None:
        self.conn = FakeConn()
        self.state = FakeState()
        self.data_logger = FakeLogger()

    def send(self, msg: mavlink.MAVLink_message) -> None:
        """Encode `msg` onto the captured link."""
        self.conn.mav.send(msg)

    def sent(self) -> list[mavlink.MAVLink_message]:
        """Decode every message sent so far, in order."""
        decoder = mavlink.MAVLink(None)
        out: list[mavlink.MAVLink_message] = []
        for raw in self.conn.sink.data:
            msg = decoder.decode(bytearray(raw))
            out.append(msg)
        return out


def bind(step: Step) -> FakeManager:
    """Bind `step` to a fresh fake link at `ORIGIN` and return the link."""
    manager = FakeManager()
    step.origin = ORIGIN
    step.mav_manager = cast("MAVLinkManager", manager)
    return manager

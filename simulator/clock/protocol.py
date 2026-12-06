"""
Wire format of the simulation clock: one fixed-size UDP datagram per message.

The conductor (see `conductor.py`) and every participant exchange these. The
layout is plain little-endian C structs, so ArduPilot SITL (C++, patched with
`--clock-gate`) speaks it without a library, as a Gazebo plugin could:

    uint32 magic   'UCLK'
    uint8  kind    Kind
    uint8  phase   Phase (meaningful for GRANT and REPORT)
    uint8  role    Role  (meaningful for HELLO)
    uint8  pad     0
    uint32 pid     participant id (GRANT: the number of departures so far)
    uint64 time_us sim time, integer microseconds (DEPARTED, ASK_DEPARTED:
                   an index in the order participants left)

Times are integer microseconds, like the SITL clock, so no float rounding ever
decides which epoch a step falls in.

Who has left the clock travels with the clock too, so a participant on another
host knows it exactly: every GRANT carries how many participants have left
before that phase was granted, and a participant that knows fewer asks for the
rest (`ASK_DEPARTED`, answered by one `DEPARTED` each). SITL ignores both.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum

MAGIC = 0x4B4C4355  # b"UCLK" read as a little-endian uint32
_FORMAT = "<IBBBBIQ"
MSG_SIZE = struct.calcsize(_FORMAT)  # 20 bytes


class Kind(IntEnum):
    """What a message means."""

    HELLO = 1  # participant -> conductor: join, before the first epoch
    REPORT = 2  # participant -> conductor: done with `phase` up to `time_us`
    GRANT = 3  # conductor -> participant: run `phase` up to `time_us`
    BYE = 4  # anyone -> conductor: participant `pid` leaves the barrier
    STOP = 5  # conductor -> participant: the run is over
    EVICT = 6  # anyone -> conductor: remove `pid` once it finishes this phase
    DEPARTED = 7  # conductor -> participant: `pid` left, `time_us`-th to leave
    ASK_DEPARTED = 8  # participant -> conductor: resend from index `time_us` on


class Phase(IntEnum):
    """
    The three barrier phases of one epoch, in order.

    * `ADVANCE` — simulators (SITL, Gazebo) run sim time up to the grant.
    * `DRAIN` — software participants read every pending input, sending nothing.
    * `ACT` — software participants handle what they drained and send outputs.
    """

    ADVANCE = 0
    DRAIN = 1
    ACT = 2


class Role(IntEnum):
    """Which phases a participant takes part in."""

    SIMULATOR = 0  # ADVANCE only
    SOFTWARE = 1  # DRAIN and ACT


PHASES_OF: dict[Role, tuple[Phase, ...]] = {
    Role.SIMULATOR: (Phase.ADVANCE,),
    Role.SOFTWARE: (Phase.DRAIN, Phase.ACT),
}


@dataclass(frozen=True)
class ClockMsg:
    """One clock datagram."""

    kind: Kind
    pid: int
    time_us: int = 0
    phase: Phase = Phase.ADVANCE
    role: Role = Role.SOFTWARE

    def pack(self) -> bytes:
        """Encode to the wire format."""
        return struct.pack(
            _FORMAT,
            MAGIC,
            self.kind,
            self.phase,
            self.role,
            0,
            self.pid,
            self.time_us,
        )

    @classmethod
    def unpack(cls, data: bytes) -> ClockMsg:
        """Decode a datagram; raise `ValueError` if it is not a clock message."""
        if len(data) != MSG_SIZE:
            raise ValueError(f"clock message must be {MSG_SIZE} bytes, got {len(data)}")
        magic, kind, phase, role, _pad, pid, time_us = struct.unpack(_FORMAT, data)
        if magic != MAGIC:
            raise ValueError(f"bad clock magic {magic:#x}")
        return cls(
            kind=Kind(kind),
            pid=pid,
            time_us=time_us,
            phase=Phase(phase),
            role=Role(role),
        )

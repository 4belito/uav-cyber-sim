"""
Simulation clock: the conductor every process of a run steps by.

See `conductor.py` for the scheme (conservative time management with
ADVANCE / DRAIN / ACT phases), `stepped.py` for how a software process plugs
in, and `protocol.py` for the wire format SITL and Gazebo also speak.
"""

from __future__ import annotations

from simulator.clock.client import ClockClient
from simulator.clock.conductor import ClockSettings, ClockStalled, Conductor
from simulator.clock.protocol import ClockMsg, Kind, Phase, Role
from simulator.clock.stepped import Stepped, run_stepped

__all__ = [
    "ClockClient",
    "ClockMsg",
    "ClockSettings",
    "ClockStalled",
    "Conductor",
    "Kind",
    "Phase",
    "Role",
    "Stepped",
    "run_stepped",
]

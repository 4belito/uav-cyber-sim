"""
Who takes part in a seeded run's clock, and how each process finds the conductor.

Participant ids are fixed by role, so the conductor's expected set is known
before any process starts:

* the Oracle: `ORACLE_PID`;
* each vehicle `sysid`: `vehicle_pid(sysid, VehRole.X)` for its SITL, Logic,
  ADS-B injector (`VEHICLE_ROLES`), and its MITM proxy when it has one;
* each GCS: `gcs_pid(index)`, by its position in the scenario.

Seeds derive from the run's master seed with `derive_seed`, so every random
generator gets its own independent, reproducible stream.
"""

from __future__ import annotations

from enum import IntEnum
from typing import TYPE_CHECKING, TypedDict

import numpy as np

from simulator.clock.protocol import Role

if TYPE_CHECKING:
    from collections.abc import Iterable

ORACLE_PID = 1
_GCS_BASE = 10_000_000


class VehRole(IntEnum):
    """A vehicle's clocked processes."""

    SITL = 1
    LOGIC = 2
    ADSB = 3
    MITM = 4


# The processes every vehicle runs on the clock, and their clock role.
VEHICLE_ROLES: dict[VehRole, Role] = {
    VehRole.SITL: Role.SIMULATOR,
    VehRole.LOGIC: Role.SOFTWARE,
    VehRole.ADSB: Role.SOFTWARE,
}
# Clock role of a vehicle's MITM proxy, on the clock only if the vehicle has one.
MITM_ROLE = Role.SOFTWARE


class ClockConfig(TypedDict):
    """What a clocked process needs: the conductor, its own id, the step."""

    host: str
    port: int
    pid: int
    step_us: int


def vehicle_pid(sysid: int, role: VehRole) -> int:
    """Return the participant id of `role` for vehicle `sysid`."""
    return 1000 * sysid + int(role)


def vehicle_participants(sysid: int, mitm: bool = False) -> dict[int, Role]:
    """
    Return every clocked process of vehicle `sysid`: participant id -> role.

    `mitm`: the vehicle has a MITM proxy, which is then on the clock too.
    """
    participants = {
        vehicle_pid(sysid, veh_role): role for veh_role, role in VEHICLE_ROLES.items()
    }
    if mitm:
        participants[vehicle_pid(sysid, VehRole.MITM)] = MITM_ROLE
    return participants


def gcs_pid(index: int) -> int:
    """Return the participant id of the `index`-th GCS of the scenario."""
    return _GCS_BASE + index


def gcs_pids(names: Iterable[str]) -> dict[str, int]:
    """Return each GCS's participant id, numbered in scenario order."""
    return {name: gcs_pid(index) for index, name in enumerate(names)}


def derive_seed(master: int, *keys: int) -> int:
    """Return an independent 31-bit seed for the stream named by `keys`."""
    state = np.random.SeedSequence([master, *keys]).generate_state(1)
    return int(state[0]) & 0x7FFFFFFF


def sitl_gate_arg(cfg: ClockConfig) -> str:
    """Return SITL's `--clock-gate` value for `cfg`."""
    return f"{cfg['host']}:{cfg['port']}:{cfg['pid']}"

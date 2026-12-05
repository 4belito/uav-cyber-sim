"""Read ground-truth trajectories back from the per-vehicle JSONL logs."""

from __future__ import annotations

import json
from typing import TYPE_CHECKING

from simulator.helpers.coordinates import GRA, ENUs

if TYPE_CHECKING:
    from pathlib import Path


def read_true_track(msgs_dir: Path, sysid: int, gra_origin: GRA) -> ENUs:
    """
    Reconstruct a vehicle's real ENU trajectory from its MAVLink log.

    The Oracle only ever receives Remote ID, which an attacker spoofs, so its
    live track is the *transmitted* position. The **real** position is recorded
    independently by ``MAVLinkManager`` as ``mavlink_in`` ``GLOBAL_POSITION_INT``
    records in ``msgs_dir / f"veh_{sysid}.jsonl"``. This reads those back and
    converts them to the local ENU frame exactly as ``RIDManager._build_rid``
    does, so the result lines up with the Oracle's own tracks.

    Returns an empty list if the log file does not exist (e.g. the vehicle never
    ran, or the logs were cleaned).
    """
    return read_true_track_timed(msgs_dir, sysid, gra_origin)[1]


def read_sim_epoch(msgs_dir: Path, sysid: int) -> float | None:
    """
    Return the vehicle's launch epoch on its sim clock (s), from its log.

    It is the `sim_epoch` record `MAVLinkManager` writes once: the exact epoch
    `VehicleState.sim_elapsed_s` counts from at runtime. Subtract it from the
    vehicle's sim times (e.g. `read_true_track_timed` times, or a
    `RIDEstimate.t` of a beacon it sent) to get "seconds after launch", the time
    base of `not_before_s`. `None` if the log is missing or has no such record.
    """
    log_path = msgs_dir / f"veh_{sysid}.jsonl"
    if not log_path.exists():
        return None
    with log_path.open() as f:
        for line in f:
            record = json.loads(line)
            if record.get("type") == "sim_epoch":
                return float(record["t"])
    return None


def read_sent_beacon_times(msgs_dir: Path, sysid: int) -> list[float]:
    """
    Return the send times (s, the vehicle's sim clock) of every distinct Remote ID
    beacon it broadcast, sorted, from its `rid_out` log records.

    Each is the beacon's `last_update`, the same value a `RIDEstimate.t` of that
    beacon carries. A beacon is re-broadcast unchanged when no new position fix
    arrived since the last one; those repeats share the timestamp and count once.
    Beacons go out on a wall-clock timer, so when the sim runs slower than real
    time there are more per sim second than the nominal rate. Empty if the log
    is missing.
    """
    log_path = msgs_dir / f"veh_{sysid}.jsonl"
    if not log_path.exists():
        return []
    with log_path.open() as f:
        return sorted(
            {
                float(record["data"]["last_update"])
                for record in map(json.loads, f)
                if record.get("type") == "rid_out"
            }
        )


def read_true_track_timed(
    msgs_dir: Path, sysid: int, gra_origin: GRA
) -> tuple[list[float], ENUs]:
    """
    Like `read_true_track`, plus each fix's vehicle sim-clock time in seconds.

    The times are `GLOBAL_POSITION_INT.time_boot_ms / 1000`: the same clock as
    the vehicle's Remote ID `last_update`, so beacon-stamped data (e.g. a
    `RIDEstimate.t`) can be matched against the truth. They are absolute clock
    values; subtract `read_sim_epoch` for time since launch.
    """
    log_path = msgs_dir / f"veh_{sysid}.jsonl"
    if not log_path.exists():
        return [], []

    times: list[float] = []
    track: ENUs = []
    with log_path.open() as f:
        for line in f:
            record = json.loads(line)
            if (
                record.get("type") != "mavlink_in"
                or record.get("msg_type") != "GLOBAL_POSITION_INT"
            ):
                continue
            data = record["data"]
            lat = data["lat"]
            lon = data["lon"]
            # lat/lon 0,0 == no EKF fix yet, not a position (Oracle drops these too).
            if lat == 0 and lon == 0:
                continue
            gra = GRA.from_global_int(lat, lon, data["alt"])
            times.append(float(data["time_boot_ms"]) / 1000.0)
            track.append(gra_origin.to_rel(gra))
    return times, track

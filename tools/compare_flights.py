"""
Compare two flights of the same scenario, vehicle by vehicle.

Meant for checking that a headless frame flies like its Gazebo counterpart
(e.g. `plane-zephyr` vs `gazebo-zephyr`, `copter-iris` vs `gazebo-iris`): run
the same scenario and seed once per visualizer, copy `simulator/data/` after
each run, then

    python tools/compare_flights.py <data_dir_a> <data_dir_b> [--sysid N ...]

Each argument is a copy of `simulator/data/` (its `msgs/veh_N.jsonl` are read)
or a single JSONL file of raw MAVLink dicts (one `msg.to_dict()` per line).
Times are vehicle boot time (`time_boot_ms`), so free and seeded runs compare
alike. Reported per vehicle:

- takeoff: time from first throttle to 1 m altitude, and the ground roll
- mission: time of each waypoint change after takeoff, total duration
- altitude, airspeed, groundspeed, throttle (mean over the mission)
- cross-track error (mean, max), bank and roll rate (max)
- path: distance from each point of one track to the other track
  (timing-free), mean / 95th percentile / max
"""

from __future__ import annotations

import argparse
import json
import math
import os
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np
import numpy.typing as npt

if TYPE_CHECKING:
    from collections.abc import Iterator

FloatArray = npt.NDArray[np.float64]
EARTH_RADIUS_M = 6378137.0
TAKEOFF_ALT_M = 1.0


@dataclass
class Flight:
    """Telemetry of one vehicle, on its boot clock (seconds)."""

    pos_t: list[float] = field(default_factory=lambda: [])
    lat: list[float] = field(default_factory=lambda: [])
    lon: list[float] = field(default_factory=lambda: [])
    alt: list[float] = field(default_factory=lambda: [])  # relative, m
    hud_t: list[float] = field(default_factory=lambda: [])
    airspeed: list[float] = field(default_factory=lambda: [])
    groundspeed: list[float] = field(default_factory=lambda: [])
    throttle: list[float] = field(default_factory=lambda: [])
    att_t: list[float] = field(default_factory=lambda: [])
    roll: list[float] = field(default_factory=lambda: [])
    rollspeed: list[float] = field(default_factory=lambda: [])
    nav_t: list[float] = field(default_factory=lambda: [])
    xtrack: list[float] = field(default_factory=lambda: [])
    wp_changes: list[tuple[float, int]] = field(default_factory=lambda: [])


def _records(path: str) -> Iterator[dict[str, object]]:
    """Yield raw MAVLink dicts from a simulator msgs file or a plain dump."""
    with open(path) as f:
        for line in f:
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(rec, dict):
                continue
            if "mavpackettype" in rec:
                yield rec  # type: ignore[misc]
            elif rec.get("type") == "mavlink_in" and isinstance(rec.get("data"), dict):
                yield rec["data"]  # type: ignore[misc]


def _num(rec: dict[str, object], key: str) -> float:
    value = rec[key]
    if not isinstance(value, (int, float)):
        raise TypeError(f"{key} is not a number")
    return float(value)


def load_flight(path: str) -> Flight:
    """Read one vehicle's telemetry; messages without a timestamp take the last one."""
    fl = Flight()
    now = 0.0
    last_seq = -1
    for rec in _records(path):
        kind = rec.get("mavpackettype")
        if "time_boot_ms" in rec:
            now = _num(rec, "time_boot_ms") / 1000.0
        if kind == "GLOBAL_POSITION_INT":
            fl.pos_t.append(now)
            fl.lat.append(_num(rec, "lat") / 1e7)
            fl.lon.append(_num(rec, "lon") / 1e7)
            fl.alt.append(_num(rec, "relative_alt") / 1000.0)
        elif kind == "VFR_HUD":
            fl.hud_t.append(now)
            fl.airspeed.append(_num(rec, "airspeed"))
            fl.groundspeed.append(_num(rec, "groundspeed"))
            fl.throttle.append(_num(rec, "throttle"))
        elif kind == "ATTITUDE":
            fl.att_t.append(now)
            fl.roll.append(math.degrees(_num(rec, "roll")))
            fl.rollspeed.append(math.degrees(_num(rec, "rollspeed")))
        elif kind == "NAV_CONTROLLER_OUTPUT":
            fl.nav_t.append(now)
            fl.xtrack.append(_num(rec, "xtrack_error"))
        elif kind == "MISSION_CURRENT":
            seq = int(_num(rec, "seq"))
            if seq != last_seq:
                fl.wp_changes.append((now, seq))
                last_seq = seq
    if not fl.pos_t:
        raise ValueError(f"{path}: no GLOBAL_POSITION_INT")
    return fl


def _window(t: list[float], v: list[float], t0: float, t1: float) -> FloatArray:
    ta = np.asarray(t)
    va = np.asarray(v, dtype=np.float64)
    return va[(ta >= t0) & (ta <= t1)]


def _enu(fl: Flight, lat0: float, lon0: float) -> FloatArray:
    lat = np.radians(np.asarray(fl.lat))
    lon = np.radians(np.asarray(fl.lon))
    east = (lon - math.radians(lon0)) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    north = (lat - math.radians(lat0)) * EARTH_RADIUS_M
    return np.column_stack([east, north, np.asarray(fl.alt)])


@dataclass
class Summary:
    """Scalar metrics of one flight."""

    takeoff_s: float
    ground_roll_m: float
    wp_times: dict[int, float]
    duration_s: float
    alt_mean: float
    airspeed_mean: float
    groundspeed_mean: float
    throttle_mean: float
    xtrack_mean: float
    xtrack_max: float
    bank_max: float
    rollrate_max: float
    t_start: float
    t_end: float


def summarize(fl: Flight) -> Summary:
    """Takeoff, mission timing and mission-window statistics."""
    pos_t = np.asarray(fl.pos_t)
    alt = np.asarray(fl.alt)
    thr_t = np.asarray(fl.hud_t)
    thr = np.asarray(fl.throttle)
    moving = thr_t[thr > 0]
    t_throttle = float(moving[0]) if moving.size else float(pos_t[0])
    airborne = pos_t[(alt > TAKEOFF_ALT_M) & (pos_t >= t_throttle)]
    t_air = float(airborne[0]) if airborne.size else math.nan

    enu = _enu(fl, fl.lat[0], fl.lon[0])
    on_roll = (pos_t >= t_throttle) & (pos_t <= t_air)
    roll_xy = enu[on_roll, :2]
    ground_roll = (
        float(np.linalg.norm(roll_xy[-1] - roll_xy[0])) if len(roll_xy) > 1 else 0.0
    )

    # mission window: from takeoff to the last waypoint change
    changes = [(t, s) for t, s in fl.wp_changes if t >= t_throttle]
    wp_times = {s: t - t_throttle for t, s in changes}
    t_end = changes[-1][0] if changes else float(pos_t[-1])
    t_start = t_air if not math.isnan(t_air) else t_throttle

    def mean(t: list[float], v: list[float]) -> float:
        w = _window(t, v, t_start, t_end)
        return float(w.mean()) if w.size else math.nan

    def amax(t: list[float], v: list[float]) -> float:
        w = _window(t, v, t_start, t_end)
        return float(np.abs(w).max()) if w.size else math.nan

    return Summary(
        takeoff_s=t_air - t_throttle,
        ground_roll_m=ground_roll,
        wp_times=wp_times,
        duration_s=t_end - t_throttle,
        alt_mean=mean(fl.pos_t, fl.alt),
        airspeed_mean=mean(fl.hud_t, fl.airspeed),
        groundspeed_mean=mean(fl.hud_t, fl.groundspeed),
        throttle_mean=mean(fl.hud_t, fl.throttle),
        xtrack_mean=float(np.abs(_window(fl.nav_t, fl.xtrack, t_start, t_end)).mean())
        if fl.nav_t
        else math.nan,
        xtrack_max=amax(fl.nav_t, fl.xtrack),
        bank_max=amax(fl.att_t, fl.roll),
        rollrate_max=amax(fl.att_t, fl.rollspeed),
        t_start=t_start,
        t_end=t_end,
    )


def path_distance(a: Flight, sa: Summary, b: Flight, sb: Summary) -> FloatArray:
    """Distance from each mission point of `a` to the nearest point of `b` (m)."""
    lat0, lon0 = a.lat[0], a.lon[0]
    pa = _enu(a, lat0, lon0)
    pb = _enu(b, lat0, lon0)
    ta, tb = np.asarray(a.pos_t), np.asarray(b.pos_t)
    pa = pa[(ta >= sa.t_start) & (ta <= sa.t_end)]
    pb = pb[(tb >= sb.t_start) & (tb <= sb.t_end)]
    if not len(pa) or not len(pb):
        return np.array([math.nan])
    d = np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2)
    return d.min(axis=1)


def report(name: str, a: Flight, b: Flight) -> None:
    """Print the side-by-side table for one vehicle."""
    sa, sb = summarize(a), summarize(b)
    rows: list[tuple[str, float, float]] = [
        ("takeoff (s)", sa.takeoff_s, sb.takeoff_s),
        ("ground roll (m)", sa.ground_roll_m, sb.ground_roll_m),
        ("mission duration (s)", sa.duration_s, sb.duration_s),
        ("altitude mean (m)", sa.alt_mean, sb.alt_mean),
        ("airspeed mean (m/s)", sa.airspeed_mean, sb.airspeed_mean),
        ("groundspeed mean (m/s)", sa.groundspeed_mean, sb.groundspeed_mean),
        ("throttle mean (%)", sa.throttle_mean, sb.throttle_mean),
        ("xtrack mean (m)", sa.xtrack_mean, sb.xtrack_mean),
        ("xtrack max (m)", sa.xtrack_max, sb.xtrack_max),
        ("bank max (deg)", sa.bank_max, sb.bank_max),
        ("roll rate max (deg/s)", sa.rollrate_max, sb.rollrate_max),
    ]
    for seq in sorted(set(sa.wp_times) & set(sb.wp_times)):
        rows.append((f"wp {seq} reached at (s)", sa.wp_times[seq], sb.wp_times[seq]))
    print(f"\n== {name}")
    print(f"{'metric':<26}{'A':>10}{'B':>10}{'B-A':>10}")
    for label, va, vb in rows:
        print(f"{label:<26}{va:>10.2f}{vb:>10.2f}{vb - va:>10.2f}")
    d_ab = path_distance(a, sa, b, sb)
    d_ba = path_distance(b, sb, a, sa)
    d = np.concatenate([d_ab, d_ba])
    print(
        f"{'path distance (m)':<26}mean {np.nanmean(d):.2f}  "
        f"p95 {np.nanpercentile(d, 95):.2f}  max {np.nanmax(d):.2f}"
    )


def vehicle_files(source: str, sysids: list[int] | None) -> dict[str, str]:
    """Map a vehicle label to its telemetry file."""
    if os.path.isfile(source):
        return {"vehicle": source}
    msgs = os.path.join(source, "msgs")
    files = sorted(f for f in os.listdir(msgs) if f.startswith("veh_"))
    out: dict[str, str] = {}
    for f in files:
        sysid = int(f.removeprefix("veh_").removesuffix(".jsonl"))
        if sysids is None or sysid in sysids:
            out[f"vehicle {sysid}"] = os.path.join(msgs, f)
    return out


def main() -> None:
    """Parse arguments and print one table per vehicle found in both runs."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("a", help="data dir copy or JSONL file (A)")
    parser.add_argument("b", help="data dir copy or JSONL file (B)")
    parser.add_argument("--sysid", type=int, nargs="*", help="vehicles to compare")
    args = parser.parse_args()
    sysids: list[int] | None = args.sysid
    fa = vehicle_files(args.a, sysids)
    fb = vehicle_files(args.b, sysids)
    if os.path.isfile(args.a) and os.path.isfile(args.b):
        report("vehicle", load_flight(fa["vehicle"]), load_flight(fb["vehicle"]))
        return
    for name in sorted(set(fa) & set(fb)):
        report(name, load_flight(fa[name]), load_flight(fb[name]))


if __name__ == "__main__":
    main()

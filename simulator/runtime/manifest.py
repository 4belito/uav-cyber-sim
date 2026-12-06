"""
Run manifest: what scenario produced the files in `data/`, and how it ended.

`Simulator.launch()` writes `data/manifest.json` describing the scenario (every
vehicle's plan, MITM and spoof specs, every GCS's controllers, the Oracle's
channel settings, speedup, git commit), and `Simulator.run()` adds the outcome.
Together with the per-process logs it makes a run's `data/` folder
self-describing, so it can be archived or exported as a labelled dataset
without the notebook that produced it.
"""

from __future__ import annotations

import dataclasses
import json
import logging
import subprocess
import time
from typing import TYPE_CHECKING, NotRequired, TypedDict

from simulator.config import DATA_PATH, PROJECT_ROOT

if TYPE_CHECKING:
    from datetime import datetime

    from simulator.oracle import Oracle

MANIFEST_PATH = DATA_PATH / "manifest.json"
SCHEMA_VERSION = 1


class RunOutcome(TypedDict):
    """Outcome fields recorded when a simulation run ends."""

    completed: bool | None
    timeout_s: float | None
    wall_time_s: float


class ClockManifest(TypedDict):
    """
    How a seeded run was clocked: what reproduces it.

    `ardupilot` is `git describe --always --dirty` of the SITL source, since
    the clock gate lives in the ArduPilot fork.
    """

    seed: int
    step_s: float
    start_time: str | None  # SITL's GPS date/time at launch (ISO 8601)
    ardupilot: str | None
    visualizer: NotRequired[VisualizerClockManifest]  # only one that simulates


class VisualizerClockManifest(TypedDict):
    """
    How a simulating visualizer (Gazebo) ran under a seeded run's clock.

    `source` is `git describe --always --dirty` of its plugin source (for
    Gazebo, the ardupilot_gazebo fork with the strict-lockstep plugin).
    """

    name: str
    seed: int
    physics_step_s: float
    source: str | None


class OracleManifest(TypedDict):
    """Oracle configuration captured in the run manifest."""

    transmission_range: float
    rid_frequency: int
    rid_enabled: bool
    network_sim: bool
    record_positions: bool
    radio: dict[str, object] | None
    seed: int | None


class VehicleManifest(TypedDict):
    """Configuration recorded for one simulated vehicle."""

    model: str
    home: dict[str, float]
    plan_spec: dict[str, object]
    mitm: dict[str, object] | None
    spoof: dict[str, object] | None
    report_rid_rx: bool
    avoidance: bool
    owner_gcs: str | None
    monitor_gcss: list[str]


class GCSManifest(TypedDict):
    """Configuration recorded for one ground control station."""

    record_positions: bool
    controllers: list[dict[str, object]]
    vehicles: list[int]


class RunManifest(TypedDict):
    """Structured scenario and outcome metadata written to the manifest."""

    schema_version: int
    created_unix: float
    git_commit: str | None
    visualizer: str
    speedup: float
    gra_origin: dict[str, float]
    oracle: OracleManifest
    vehicles: dict[str, VehicleManifest]
    gcss: dict[str, GCSManifest]
    run: RunOutcome | None
    clock: NotRequired[ClockManifest]  # seeded runs only


def _git_commit(args: tuple[str, ...] = ("rev-parse", "HEAD")) -> str | None:
    try:
        out = subprocess.run(
            ["git", *args],
            cwd=PROJECT_ROOT,
            capture_output=True,
            text=True,
            timeout=2.0,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    return out.stdout.strip() or None if out.returncode == 0 else None


def git_describe(submodule: str) -> str | None:
    """Return `git describe --always --dirty` of a submodule of this repo."""
    return _git_commit(("-C", submodule, "describe", "--always", "--dirty"))


def clock_manifest(
    seed: int,
    step_s: float,
    start_time: datetime | None,
    visualizer: VisualizerClockManifest | None = None,
) -> ClockManifest:
    """Describe a seeded run's clock, with the ArduPilot source it ran on."""
    manifest: ClockManifest = {
        "seed": seed,
        "step_s": step_s,
        "start_time": None if start_time is None else start_time.isoformat(),
        "ardupilot": git_describe("ardupilot"),
    }
    if visualizer is not None:
        manifest["visualizer"] = visualizer
    return manifest


def build_manifest(oracle: Oracle, *, visualizer: str, speedup: float) -> RunManifest:
    """Describe the scenario `oracle` holds, as launched."""
    radio = oracle.radio
    vehicles: dict[str, VehicleManifest] = {}
    for sysid, veh in sorted(oracle.vehicles.items()):
        vehicles[str(sysid)] = {
            "model": str(veh.model),
            "home": veh.home._asdict(),
            "plan_spec": veh.plan.get_spec().to_dict(),
            "mitm": None if veh.mitm is None else veh.mitm.get_spec().to_dict(),
            "spoof": veh.spoof_spec(),
            "report_rid_rx": veh.report_rid_rx,
            "avoidance": veh.avoidance,
            "owner_gcs": None if veh.owner_gcs is None else veh.owner_gcs.name,
            "monitor_gcss": [g.name for g in veh.monitor_gcs],
        }
    gcss: dict[str, GCSManifest] = {
        name: {
            "record_positions": gcs.record_positions,
            "controllers": [spec.to_dict() for spec in gcs.controllers],
            "vehicles": [veh.sysid for veh in gcs.vehicles],
        }
        for name, gcs in sorted(oracle.gcss.items())
    }
    return {
        "schema_version": SCHEMA_VERSION,
        "created_unix": time.time(),
        "git_commit": _git_commit(),
        "visualizer": visualizer,
        "speedup": speedup,
        "gra_origin": oracle.gra_origin._asdict(),
        "oracle": {
            "transmission_range": oracle.transmission_range,
            "rid_frequency": oracle.rid_frequency,
            "rid_enabled": oracle.rid_enabled,
            "network_sim": oracle.network_sim,
            "record_positions": oracle.record_positions,
            "radio": None if radio is None else dataclasses.asdict(radio),
            "seed": oracle.seed,
        },
        "vehicles": vehicles,
        "gcss": gcss,
        "run": None,
    }


def write_manifest(manifest: RunManifest) -> None:
    """Write `manifest` to `MANIFEST_PATH` (best effort: a failure only warns)."""
    try:
        MANIFEST_PATH.parent.mkdir(parents=True, exist_ok=True)
        MANIFEST_PATH.write_text(json.dumps(manifest, indent=2, default=str))
    except OSError as e:
        logging.warning(f"Could not write the run manifest: {e}")

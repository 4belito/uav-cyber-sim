"""Tools to stop simulation processes and clean up log files."""

from __future__ import annotations

import contextlib
import glob
import os
import shutil
import subprocess
import time
from typing import TYPE_CHECKING

from simulator.config import (
    ARDU_LOGS_PATH,
    DATA_PATH,
    LOGS_PATH,
    MISSIONS_PATH,
    RUNTIME_GAZEBO_MODELS,
    RUNTIME_GAZEBO_WORLDS,
)
from simulator.helpers.processes import PROCESS_REGISTRY, stop_registered

if TYPE_CHECKING:
    from pathlib import Path

# `pkill -f` patterns for every process the simulator spawns. Matching the
# inner command also kills its `xterm`/`bash -c` wrapper, so wrappers need no
# entry of their own.
ALL_PROCESSES = [
    # One pattern for every `python3 -m simulator.<module>` child.
    "python3 -m simulator.",
    # ArduPilot SITL binaries ("arducopter" also matches "arducopter-heli").
    "arduplane",
    "arducopter",
    "ardurover",
    "ardusub",
    # Visualizers.
    "gazebo",
    "gzserver",
    "gzclient",
    "QGroundControl",
    # Live Gazebo markers (`simulator/visualizer/gazebo/live_markers.py`).
    "marker_bridge",
    # ADS-B virtual serial cable.
    "socat",
]

ALL_FOLDERS = [
    DATA_PATH,
    LOGS_PATH,
    ARDU_LOGS_PATH,
    RUNTIME_GAZEBO_MODELS,
    RUNTIME_GAZEBO_WORLDS,
]


def graceful_terminate(patterns: list[str], grace: float = 2.0) -> None:
    """
    Send SIGTERM to matching processes and wait up to `grace`s for them to go.

    Name-based fallback for processes missing from the process registry (see
    `simulator.helpers.processes.terminate_groups` for the registered ones).
    Lets a managed process (see `simulator.helpers.shutdown.ManagedProcess`)
    wind down its work loops and flush before a harder
    `kill_processes` sweep arrives. Processes without a handler just exit on the
    default SIGTERM action; any still alive once `grace` elapses are left for
    the SIGKILL sweep. Matching is by `pkill -f`, so a pattern reaches the real
    process regardless of any `xterm`/`bash -c` wrapper it was launched in.
    """
    for pattern in patterns:
        subprocess.run(["pkill", "-TERM", "-f", pattern], check=False)

    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        still_alive = any(
            subprocess.run(["pgrep", "-f", p], capture_output=True).returncode == 0
            for p in patterns
        )
        if not still_alive:
            break
        time.sleep(0.05)


def kill_processes(victims: list[str], wait_timeout: float = 2.0) -> None:
    """Kill all related processes and wait until they are gone."""
    for process in victims:
        subprocess.run(["pkill", "-9", "-f", process], check=False)

    deadline = time.monotonic() + wait_timeout
    while time.monotonic() < deadline:
        still_alive = [
            p
            for p in victims
            if subprocess.run(["pgrep", "-f", p], capture_output=True).returncode == 0
        ]
        if not still_alive:
            break
        time.sleep(0.05)


def clean_adsb_ptys() -> None:
    """Remove stale socat PTY symlinks from previous runs."""
    for path in glob.glob("/tmp/adsb_*"):
        with contextlib.suppress(OSError):
            os.unlink(path)


def del_folder(path: Path):
    """Ensure a clean folder by deleting and recreating it."""
    if path.exists():
        shutil.rmtree(path)


# Entries kept by `reset_run_outputs`: inputs written *before* a launch (plans
# save their mission files while the scenario is being built) and the process
# registry, which may still list another live kernel's processes.
RUN_INPUTS: frozenset[Path] = frozenset({MISSIONS_PATH, PROCESS_REGISTRY})


def reset_run_outputs() -> None:
    """
    Delete every output of a previous run from `data/`, `logs/` and the SITL logs.

    Loggers append, so without this a second launch in the same kernel (without
    re-running `clean()`) would mix two runs in one file. Inputs (`RUN_INPUTS`)
    are kept. The processes that wrote the outputs must already be stopped.
    """
    for folder in (DATA_PATH, LOGS_PATH):
        if not folder.exists():
            continue
        for entry in folder.iterdir():
            if entry in RUN_INPUTS:
                continue
            if entry.is_dir() and not entry.is_symlink():
                shutil.rmtree(entry, ignore_errors=True)
            else:
                entry.unlink(missing_ok=True)
    del_folder(ARDU_LOGS_PATH)
    for folder in (DATA_PATH, LOGS_PATH, ARDU_LOGS_PATH):
        folder.mkdir(parents=True, exist_ok=True)


def _close_oracles() -> None:
    """Close all active Oracle ZMQ contexts in the current kernel."""
    from simulator.oracle import Oracle

    Oracle.close_active_instances()


def _kill_stale_sim_sockets(
    base: int = 5760, span: int = 20, extra_ports: tuple[int, ...] = (11345,)
) -> None:
    """
    Kill any process holding a TCP port in the simulation range.

    SITL binds sequential ports starting at base (SERIAL0–SERIAL9). If a
    previous Oracle ZMQ socket in another kernel holds e.g. port base+5
    (RID_DOWN / SERIAL5), SITL will fail to bind it and exit.  `fuser -k`
    works without root on processes owned by the same user.

    ``extra_ports`` covers non-contiguous ports outside that range. The Gazebo
    master binds 11345; a stale ``gzserver`` left there makes the next Gazebo
    launch abort with "Address already in use", so it is freed here too.
    """
    ports = [f"{port}/tcp" for port in range(base, base + span)]
    ports += [f"{port}/tcp" for port in extra_ports]
    subprocess.run(["fuser", "-k", "-KILL", *ports], capture_output=True)
    time.sleep(0.5)


def clean(
    victim_processes: list[str] = ALL_PROCESSES,
    del_folders: list[Path] | None = None,
    reset_folders: list[Path] = ALL_FOLDERS,
) -> None:
    """
    End the simulation and free all ports it used.

    Every registered process group (see `simulator.helpers.processes`) is
    stopped gracefully first, whoever launched it, so processes still running
    flush their data and QGroundControl/Gazebo exit cleanly; the name-based
    SIGKILL sweep then catches anything unregistered.
    """
    if del_folders is None:
        del_folders = []
    _close_oracles()
    stop_registered()
    kill_processes(victim_processes)
    _kill_stale_sim_sockets()
    clean_adsb_ptys()
    for folder in reset_folders + del_folders:
        del_folder(folder)
    for folder in reset_folders:
        folder.mkdir(parents=True, exist_ok=True)

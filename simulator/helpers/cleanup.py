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
from simulator.helpers.processes import (
    PROCESS_REGISTRY,
    stop_registered,
    terminate_marked,
)

if TYPE_CHECKING:
    from collections.abc import Iterable
    from pathlib import Path

ALL_FOLDERS = [
    DATA_PATH,
    LOGS_PATH,
    ARDU_LOGS_PATH,
    RUNTIME_GAZEBO_MODELS,
    RUNTIME_GAZEBO_WORLDS,
]


def clean_adsb_ptys(sysids: Iterable[int] | None = None) -> None:
    """
    Remove socat PTY symlinks (`/tmp/adsb_<sysid>_*`) left by a run.

    `sysids` limits it to those vehicles (a run's own); default: all of them.
    """
    if sysids is None:
        paths = glob.glob("/tmp/adsb_*")
    else:
        paths = [p for s in sysids for p in glob.glob(f"/tmp/adsb_{s}_*")]
    for path in paths:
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


# Gazebo's master port: one per machine, so a stale `gzserver` on it (e.g. one
# started outside the simulator) cannot be allocated around like vehicle ports.
GAZEBO_MASTER_PORT = 11345


def _free_gazebo_master_port() -> None:
    """
    Kill whatever still holds Gazebo's master TCP port.

    A stale `gzserver` there makes the next Gazebo launch abort with "Address
    already in use". Vehicle ports need no such sweep: `Simulator` probes each
    vehicle's whole port block and skips busy ones. `fuser -k` works without root
    on processes owned by the same user.
    """
    result = subprocess.run(
        ["fuser", "-k", "-KILL", f"{GAZEBO_MASTER_PORT}/tcp"], capture_output=True
    )
    if result.returncode == 0:  # something was holding it
        time.sleep(0.5)


def clean(
    del_folders: list[Path] | None = None,
    reset_folders: list[Path] = ALL_FOLDERS,
) -> None:
    """
    End every simulation run and wipe the output folders, for a fresh experiment.

    Stops every process any run launched (whichever kernel or script started
    it): first the registered process groups (see `simulator.helpers.processes`),
    gracefully, so running processes flush their data and QGroundControl/Gazebo
    exit cleanly; then any other process carrying a run marker
    (`terminate_marked`). Processes the simulator did not start are never
    touched, whatever their name, and neither are the kernels/scripts that own
    runs.
    """
    if del_folders is None:
        del_folders = []
    _close_oracles()
    stop_registered()
    terminate_marked()
    _free_gazebo_master_port()
    clean_adsb_ptys()
    for folder in reset_folders + del_folders:
        del_folder(folder)
    for folder in reset_folders:
        folder.mkdir(parents=True, exist_ok=True)

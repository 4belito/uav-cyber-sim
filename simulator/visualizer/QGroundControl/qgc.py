"""
QGroundControl (QGC) visualizer module for UAV-CYBER-SIM.

This module defines the QGC class, a Simulator subclass that automates the launch of
QGroundControl and configures it to connect to multiple ArduPilot UAV instances via TCP.
It modifies the QGroundControl.ini file to set up connection links for each UAV.
"""

from __future__ import annotations

import contextlib
import glob
import logging
import os
import subprocess
from dataclasses import dataclass
from typing import TYPE_CHECKING

import folium
from IPython.display import display  # type: ignore

from simulator.config import QGC_PATH, Color, SimPort
from simulator.entities import SimVehicle, Vehicle
from simulator.helpers.processes import create_process
from simulator.visualizer.visualizer import Visualizer

if TYPE_CHECKING:
    from simulator.helpers.coordinates import (
        GRA,
        GRAPose,
    )


@dataclass
class QGCMarker:
    """Visual waypoint with position, color, size, and transparency in Gazebo."""

    name: str
    pos: GRA
    color: Color


QGCMarkers = list[QGCMarker]


def _qt_shm_key(path: str) -> int:
    """Return `ftok(path, 'Q')`, the SysV key Qt's `QSharedMemory` uses for `path`."""
    st = os.stat(path)
    return (ord("Q") << 24) | ((st.st_dev & 0xFF) << 16) | (st.st_ino & 0xFFFF)


def clear_stale_run_guard() -> None:
    """
    Remove QGroundControl's single-instance lock left by a killed QGC.

    QGC guards against a second instance with a Qt `QSharedMemory` segment
    (keyed by a `/tmp/qipc_sharedmemory_*` file). Qt destroys it when the last
    process detaches, but a QGC killed with SIGKILL — as `clean()` and
    `Simulator.stop()` do — never detaches, so the segment survives and the next
    launch shows only an "A second instance of QGroundControl is already
    running" dialog (its output is discarded, so nothing else tells you).

    With no QGC process alive, any such segment with nothing attached is stale
    and safe to remove. `Simulator.stop()` now SIGTERMs QGC first, but this
    stays as the safety net for a QGC that was hard-killed anyway (e.g. by
    `clean()`'s name sweep, or a QGC that ignores SIGTERM).
    """
    alive = subprocess.run(["pgrep", "-x", "QGroundControl"], capture_output=True)
    if alive.returncode == 0:
        return  # a real instance holds it
    keys: set[int] = set()
    for path in glob.glob("/tmp/qipc_sharedmemory_*"):
        with contextlib.suppress(OSError):
            keys.add(_qt_shm_key(path))
    try:
        with open("/proc/sysvipc/shm") as f:
            rows = [line.split() for line in f.readlines()[1:]]
    except OSError:
        return  # not Linux
    for row in rows:
        key, shmid, nattch = int(row[0]), row[1], int(row[6])
        if key in keys and nattch == 0:
            subprocess.run(["ipcrm", "-m", shmid], capture_output=True)
            logging.info("🗺️  Removed a stale QGroundControl instance lock")


@dataclass
class QGCVehicle(Vehicle):
    """Represents a vehicle with a model and a trajectory."""

    home: GRAPose
    marker_traj: QGCMarkers


class QGC(Visualizer[QGCVehicle]):
    """
    QGroundControl visualizer class.

    This class manages the launch and setup of QGroundControl as the visual interface
    for monitoring and interacting with multiple UAVs. It automatically updates the
    QGroundControl.ini file to add or remove TCP link configurations.

    """

    def __init__(
        self,
        gra_origin: GRAPose,
    ):
        super().__init__(gra_origin)
        self.markers: QGCMarkers = []

    @property
    def name(self) -> str:
        """Name of the visualizer."""
        return "QGroundControl"

    def add_sitl_args(self, vehicle: SimVehicle) -> list[str]:
        """Add QGroundControl telematry serial port."""
        return ["--serial6", f"udpclient:127.0.0.1:{SimPort.QGC_TELEM}"]

    def gra_home(self, vehicle: SimVehicle) -> GRAPose:
        """Return the home position for a given Vehicle."""
        visveh = self.vehicles[vehicle.sysid]
        return visveh.home

    def launch(self, port_offsets: dict[int, int]):
        """
        Launch QGroundControl, with its voice announcements disabled.

        QGC's text-to-speech goes through the system speech-dispatcher, which
        on this kind of host (VNC session, no usable audio) deadlocks on the
        first utterance; every later QGC launch then blocks at startup waiting
        for it, with no window and no error. Pointing `SPEECHD_ADDRESS` at a
        socket that does not exist makes QGC's connection fail at once (its
        autospawn is refused or harmless), so QGC starts without speech.
        """
        clear_stale_run_guard()
        env = os.environ.copy()
        env["SPEECHD_ADDRESS"] = "unix_socket:/tmp/uav-cyber-sim-no-speechd.sock"
        create_process(
            cmd=" ".join([os.path.expanduser(QGC_PATH), "--appimage-extract-and-run"]),
            visible=False,
            title="QGroundControl",
            suppress_output=True,
            env=env,
            role="qgroundcontrol",
        )
        logging.info(
            "🗺️  QGroundControl launched for 2D visualization — simulation powered "
            "by ArduPilot SITL."
        )

    def preview(self):
        """Display the vehicles trajectories and origin in GRA coordinates."""
        lat0, lon0, *_ = self.gra_origin
        m = folium.Map(location=[lat0, lon0], zoom_start=18)

        # Plot each UAV's path
        for marker in self.markers:  # add more colors if needed
            marker.pos.draw(m, marker.name, marker.color)
        display(m)

    def get_visvehicle(self, vehicle: SimVehicle):
        """Convert a SimVehicle to a QGCVehicle."""
        graunpose_origin = self.gra_origin.unpose()
        home = graunpose_origin.pose().to_abs(vehicle.home)
        mtraj: QGCMarkers = []
        for i, wp in enumerate(vehicle.waypoints):
            gra_wp = graunpose_origin.to_abs(wp)
            mtraj.append(
                QGCMarker(
                    name=f"veh{vehicle.sysid}_wp{i}",
                    pos=gra_wp,
                    color=vehicle.color,
                )
            )
        self.markers.extend(mtraj)
        return QGCVehicle(home=home, marker_traj=mtraj, model=vehicle.model)

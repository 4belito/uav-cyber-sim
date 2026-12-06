"""
QGroundControl (QGC) visualizer module for UAV-CYBER-SIM.

This module defines the QGC visualizer: it launches QGroundControl as a view-only
display, fed by a one-way relay from each vehicle's SITL (see `relay.py`).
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

from simulator.config import (
    QGC_PATH,
    QGC_VIEW_PARAMS_PATH,
    Color,
    Firmware,
    SimPort,
    VehPort,
)
from simulator.entities import SimVehicle, Vehicle
from simulator.external.sitl import resolve_sitl_build
from simulator.helpers.connections.mavlink.customtypes.mission import MissionLoader
from simulator.helpers.math import connection_id
from simulator.helpers.processes import create_process
from simulator.planner.plans.auto import AutoPlan
from simulator.visualizer.QGroundControl.param_snapshot import (
    ParamValue,
    snapshot_params,
)
from simulator.visualizer.QGroundControl.relay import ViewerRelay
from simulator.visualizer.visualizer import Visualizer

if TYPE_CHECKING:
    from pymavlink.dialects.v20.ardupilotmega import (
        MAVLink_mission_item_message as ItemMsg,
    )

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
    process detaches, but a QGC killed with SIGKILL never detaches, so the
    segment survives and the next launch shows only an "A second instance of
    QGroundControl is already running" dialog (its output is discarded, so
    nothing else tells you).

    With no QGC process alive, any such segment with nothing attached is stale
    and safe to remove. `Simulator.stop()` and `clean()` SIGTERM QGC first, but
    this stays as the safety net for a QGC that was hard-killed anyway (one that
    ignored SIGTERM for the grace period, or killed outside the simulator).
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

    QGC only watches: SITL keeps its SERIAL1 as a TCP listener (`ARP_SERIAL1`)
    and a one-way `ViewerRelay` carries it to QGC, dropping everything QGC
    sends, so nothing done in QGC changes the simulation.
    """

    def __init__(self, gra_origin: GRAPose):
        super().__init__(gra_origin)
        self.markers: QGCMarkers = []
        # sysid -> mission file of its AutoPlan (served by the relay)
        self.mission_paths: dict[int, str] = {}
        # sysid -> (SITL frame, firmware, parameter files): the relay's snapshot
        self.sitl_inputs: dict[int, tuple[str, Firmware, list[str]]] = {}
        self._relay: ViewerRelay | None = None

    @property
    def name(self) -> str:
        """Name of the visualizer."""
        return "QGroundControl"

    def add_sitl_args(self, vehicle: SimVehicle) -> list[str]:
        """
        Open SERIAL1 for the relay.

        SERIAL1 is a TCP listener on `base_port + 2` (`tcp:2`, also SITL's
        default, stated so `ARP_SERIAL1` never rests on a default) that the
        relay reads; `--active-serial 1` (fork option) makes ArduPilot treat it
        as an active link although it never receives anything, so it also gets
        the broadcasts sent only to active links (parameter changes, COLLISION).
        """
        return ["--serial1", "tcp:2", "--active-serial", "1"]

    def sitl_param_files(self, vehicle: SimVehicle) -> list[str]:
        """Stream rates on SERIAL1, since QGC's own requests are dropped."""
        return [str(QGC_VIEW_PARAMS_PATH)]

    def gra_home(self, vehicle: SimVehicle) -> GRAPose:
        """Return the home position for a given Vehicle."""
        visveh = self.vehicles[vehicle.sysid]
        return visveh.home

    def launch(self, port_offsets: dict[int, int]):
        """
        Start the relay, then QGroundControl.

        The relay serves each `AutoPlan` mission from its file, so QGC can start
        at once: its single mission download, at connect, finds the waypoints
        even before Logic has uploaded them.
        """
        self._start_relay(port_offsets)
        self._launch_qgc()

    def _start_relay(self, port_offsets: dict[int, int]) -> None:
        """Start the one-way relay for every vehicle still registered."""
        links: dict[int, tuple[int, list[ItemMsg], list[ParamValue]]] = {}
        for sysid in self.vehicles:
            items: list[ItemMsg] = []
            path = self.mission_paths.get(sysid)
            if path is not None:
                mission = MissionLoader(connection_id(sysid), 1)
                items = [mission.wp(i) for i in range(mission.load(path))]
            port = VehPort.ARP_SERIAL1 + port_offsets[sysid]
            params = self._vehicle_params(sysid)
            links[connection_id(sysid)] = (port, items, params)
        self._relay = ViewerRelay(links, ("127.0.0.1", int(SimPort.QGC_TELEM)))
        self._relay.start()

    def _vehicle_params(self, sysid: int) -> list[ParamValue]:
        """
        Return the parameters the relay shows QGC for `sysid`.

        The snapshot of its SITL build and parameter stack, with its own
        `MAV_SYSID`. If the snapshot fails, `MAV_SYSID` alone: QGC then still
        draws the mission but opens "Vehicle Setup" (click Back for the map).
        """
        mav_sysid = ParamValue("MAV_SYSID", float(connection_id(sysid)), 4)
        frame, firmware, parms = self.sitl_inputs[sysid]
        try:
            binary, model, defaults = resolve_sitl_build(frame, firmware)
            stack = [*defaults, *parms, str(QGC_VIEW_PARAMS_PATH)]  # as SITL's
            params = snapshot_params(binary, model, stack)
        except Exception:
            logging.exception(
                f"🗺️  Vehicle {sysid}: no parameter snapshot; QGC gets MAV_SYSID only"
            )
            return [mav_sysid]
        return [mav_sysid if p.name == "MAV_SYSID" else p for p in params]

    def stop(self) -> None:
        """Stop the relay, if one runs."""
        if self._relay is not None:
            self._relay.stop()
            self._relay = None

    def _launch_qgc(self) -> None:
        """
        Start QGroundControl, with its voice announcements disabled.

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
        self.sitl_inputs[vehicle.sysid] = (
            vehicle.model(self.name),
            vehicle.model.firmware,
            vehicle.parms,
        )
        if isinstance(vehicle.plan, AutoPlan):
            self.mission_paths[vehicle.sysid] = vehicle.plan.mission_path
        else:
            self.mission_paths.pop(vehicle.sysid, None)
        return QGCVehicle(home=home, marker_traj=mtraj, model=vehicle.model)

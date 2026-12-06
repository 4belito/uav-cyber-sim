"""
Launch the OS processes that make up one simulated vehicle.

Exactly one component owns a vehicle's processes: the first GCS assigned to it,
or the Simulator itself when the vehicle is monitored by no GCS at all. Both
call in here so the launch order (MITM -> ADS-B -> logic -> SITL) is
defined in a single place.
"""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING

from simulator.config import ARDU_LOGS_PATH, ENV_CMD_ARP, ENV_CMD_PYT, VehPort
from simulator.helpers.connections.ports import wait_for_port
from simulator.helpers.processes import SimProcess, create_process

if TYPE_CHECKING:
    from collections.abc import Container
    from subprocess import Popen

    from simulator.configs import GCSVehicleConfig

VehicleProcesses = dict[SimProcess, "Popen[bytes]"]


def launch_vehicle(
    veh_config: GCSVehicleConfig,
    terminals: Container[SimProcess],
    suppress: Container[SimProcess],
) -> VehicleProcesses:
    """
    Spawn every process of one vehicle and return them keyed by role.

    Launch order is MITM -> ADS-B -> logic -> SITL. The MITM goes first so its
    UDP listeners are bound before Logic and the GCS retarget their senders at
    it. The ADS-B injector must be listening (`ADSB_SERIAL5`) before SITL
    starts: SITL's SERIAL5 connects to it, and a refused connect would stall
    SITL for a second per retry. Each process runs in its own process group
    and is recorded in the process registry, so `Simulator.stop()` can reach
    it even though it was launched from a GCS process.
    """
    sysid = veh_config["sysid"]
    procs: VehicleProcesses = {}
    mitm_enabled = veh_config.get("mitm", False)

    # MITM proxy (interposed on GCS<->Logic links)
    if mitm_enabled and veh_config["mitm_cmd"]:
        p_mitm = create_process(
            veh_config["mitm_cmd"],
            after="exec bash",
            visible=SimProcess.MITM in terminals,
            suppress_output=SimProcess.MITM in suppress,
            title=f"MITM: Vehicle {sysid}",
            env_cmd=ENV_CMD_PYT,
            new_process_group=True,
            role=SimProcess.MITM,
            sysid=sysid,
        )
        logging.debug(f"MITM proxy for vehicle {sysid} launched (PID {p_mitm.pid})")
        procs[SimProcess.MITM] = p_mitm

    # ADS-B injector
    p_adsb = create_process(
        veh_config["adsb_cmd"],
        after="exec bash",
        visible=SimProcess.ADSB_INJECTOR in terminals,
        suppress_output=SimProcess.ADSB_INJECTOR in suppress,
        title=f"ADSB injector: Vehicle {sysid}",
        env_cmd=ENV_CMD_PYT,
        new_process_group=True,
        role=SimProcess.ADSB_INJECTOR,
        sysid=sysid,
    )
    logging.debug(f"ADSB injector for vehicle {sysid} launched (PID {p_adsb.pid})")
    procs[SimProcess.ADSB_INJECTOR] = p_adsb
    wait_for_port(
        VehPort.ADSB_SERIAL5 + veh_config["veh_port_offset"],
        timeout=0.05,
        startup_delay=0,
    )

    # Logic
    p_logic = create_process(
        veh_config["logic_cmd"],
        after="exec bash",
        visible=SimProcess.LOGIC in terminals,
        suppress_output=SimProcess.LOGIC in suppress,
        title=f"Vehicle logic: Vehicle {sysid}",
        env_cmd=ENV_CMD_PYT,
        new_process_group=True,
        role=SimProcess.LOGIC,
        sysid=sysid,
    )
    logging.debug(f"Vehicle logic for vehicle {sysid} launched (PID {p_logic.pid})")
    procs[SimProcess.LOGIC] = p_logic

    # ArduPilot SITL
    ardu_log_folder = ARDU_LOGS_PATH / f"veh_{sysid}"
    ardu_log_folder.mkdir(parents=True, exist_ok=True)
    p_ard = create_process(
        veh_config["ardupilot_cmd"],
        after="exec bash",
        visible=SimProcess.ARDUPILOT in terminals,
        suppress_output=SimProcess.ARDUPILOT in suppress,
        title=f"ArduPilot SITL Launcher: Vehicle {sysid}",
        env_cmd=ENV_CMD_ARP,
        new_process_group=True,
        cwd=str(ardu_log_folder),
        role=SimProcess.ARDUPILOT,
        sysid=sysid,
    )
    logging.debug(f"ArduPilot SITL vehicle {sysid} launched (PID {p_ard.pid})")
    procs[SimProcess.ARDUPILOT] = p_ard

    return procs

"""GCS process: monitor vehicles over MAVLink, run its controllers, log trajectories."""

from __future__ import annotations

import argparse
import json
import logging
import pickle
import time
from concurrent import futures
from typing import TYPE_CHECKING, cast

import pymavlink.dialects.v20.ardupilotmega as mavlink
import zmq
from pymavlink import mavutil

from simulator.config import (
    DATA_PATH,
    LOGS_PATH,
    SimPort,
    VehPort,
)
from simulator.control import ControllerSpec, GCSContext, poll_timeout
from simulator.helpers.connections import create_udp_conn, create_zmq_socket
from simulator.helpers.connections.mavlink.customenums.customcmd import CustomCmd
from simulator.helpers.coordinates import GRA, GRAs
from simulator.helpers.logging.data_logger import DataLogger
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.processes import SimProcess, terminate_groups
from simulator.helpers.shutdown import ManagedProcess, run_process
from simulator.params.simulation import HEARTBEAT_FREQUENCY
from simulator.runtime.gcs_runtime import VehicleRuntime
from simulator.runtime.vehicle_launcher import launch_vehicle

if TYPE_CHECKING:
    from collections.abc import Sequence
    from subprocess import Popen

    from simulator.configs import GCSVehicleConfig
    from simulator.helpers.connections import MAVConnection


heartbeat_event = mavutil.periodic_event(HEARTBEAT_FREQUENCY)


def main():
    """Run a GCS instance to monitor Vehicles."""
    config_path, verbose = parse_arguments()
    with open(config_path) as f:
        gcs_config = json.load(f)
    setup_logging(
        LOGS_PATH / "GCSs" / f"GCS_{gcs_config['name']}.log",
        verbose=verbose,
        console_output=True,
    )
    # Rebuild the controller specs here, where the JSON is read: GCS takes objects.
    specs = [ControllerSpec.build(d) for d in gcs_config.pop("controllers", [])]
    gcs = GCS(**gcs_config, controllers=specs)
    run_process(gcs)


class GCS(ManagedProcess):
    """Ground Control Station for monitoring vehicles and logging trajectories."""

    def __init__(
        self,
        name: str,
        vehicles: list[GCSVehicleConfig],
        oracle_port_offset: int,
        terminals: list[SimProcess],
        suppress: list[SimProcess],
        gra_origin: dict[str, float],
        record_positions: bool = True,
        controllers: Sequence[ControllerSpec] = (),
    ) -> None:
        super().__init__()
        self.name = name
        # Origin for resolving an intervention's ENU waypoints to geodetic targets.
        self.gra_origin = GRA(**gra_origin)
        self.vehicles = vehicles
        self.sysids = [vehconfig["sysid"] for vehconfig in vehicles]
        self.n_vehicles = len(self.sysids)
        # Whether this GCS owns (launches) each vehicle, vs. only monitoring it.
        self.owns: dict[int, bool] = {
            vehconfig["sysid"]: vehconfig["owner"] for vehconfig in vehicles
        }
        self.terminals = set(terminals)
        self.suppress = set(suppress)
        self.vehruntimes = {vehrun.sysid: vehrun for vehrun in self._launch_vehicles()}
        self.conns = {sysid: vehrun.conn for sysid, vehrun in self.vehruntimes.items()}
        self._ctx = zmq.Context()
        self._done_sock = create_zmq_socket(
            self._ctx,
            zmq.DEALER,
            SimPort.ORC_DONE,
            offset=oracle_port_offset,
            timeout=-1,
            identity=f"gcs-{self.name}".encode(),
        )

        # Trajectory logging
        self.record_positions = record_positions
        self.paths: dict[int, GRAs] = {sysid: [] for sysid in self.sysids}

        # Controllers (interventions, localization, observer game, ...), built in
        # the order they were added to the SimGCS: a later one may use an earlier.
        cmd_conns: dict[int, MAVConnection] = {
            sysid: vehrun.cmd_conn
            for sysid, vehrun in self.vehruntimes.items()
            if vehrun.cmd_conn is not None
        }
        self.control = GCSContext(self.name, self.gra_origin, self.sysids[:], cmd_conns)
        for spec in controllers:
            self.control.add(spec)
        logging.info(f" GCS {self.name} started with {self.n_vehicles} Vehicles")

    def run(self) -> None:
        """
        Run the GCS monitoring loop until all Vehicles complete their missions.

        On a normal finish every monitored vehicle has reported done, so the GCS
        reports DONE to the Oracle and waits for its ACK. On shutdown (a timeout
        delivers SIGTERM — see `ManagedProcess`) the monitor loops break early
        and the handshake is skipped, since the Oracle is already winding down
        and no ACK would come. Either way `close` runs last, flushing the
        recorded trajectories.
        """
        try:
            sysids_snapshot = tuple(self.sysids)

            # A GCS may monitor no vehicle at all -> nothing to wait for.
            results: list[bool] = []
            if sysids_snapshot:
                with futures.ThreadPoolExecutor(
                    max_workers=len(sysids_snapshot)
                ) as executor:
                    futures_list = [
                        executor.submit(self._monitor_vehicle, sysid)
                        for sysid in sysids_snapshot
                    ]

                    for f in futures.as_completed(futures_list):
                        results.append(f.result())

            n_failed = results.count(False)
            if n_failed:
                logging.warning(
                    f"⚠️ {n_failed}/{len(results)} Vehicles failed their mission"
                )
            else:
                logging.info("All Vehicles assigned have completed their missions")

            if not self.stopping:
                self._done_sock.send_string("DONE")  # type: ignore
                logging.info("DONE message sent to Oracle")
                self._wait_until_ack()
        finally:
            # Flush even when `run` is called directly rather than via `run_process`.
            self.run_close_once()

    def close(self) -> None:
        """
        Flush recorded trajectories and release the Oracle socket.

        Runs on every exit — a completed run or a signalled shutdown — so a
        timed-out hijack that never reported `LOGIC_DONE` still leaves a
        `trajectories_<name>.pkl` to plot.
        """
        for controller in self.control.controllers:
            controller.stop()
        if self.record_positions:
            trajectory_file = DATA_PATH / f"trajectories_{self.name}.pkl"
            with open(trajectory_file, "wb") as file:
                pickle.dump(self.paths, file)
            n = sum(len(p) for p in self.paths.values())
            logging.info(f"{n} positions saved to '{trajectory_file}'")

        self._done_sock.close(linger=0)
        self._ctx.term()

    def _wait_until_ack(self):
        """Wait until Oracle acknowledges DONE message."""
        while True:
            try:
                msg = self._done_sock.recv_string()
            except zmq.Again:
                continue

            if msg == "ACK":
                return
            else:
                logging.warning(f"GCS {self.name} ignoring unexpected message: {msg}")

    def _launch_vehicles(self) -> list[VehicleRuntime]:
        """Launch ArduPilot and logic processes for each Vehicle."""
        with futures.ThreadPoolExecutor() as executor:
            vehruns = list(executor.map(self._launch_vehicle, range(self.n_vehicles)))
        return vehruns

    def _launch_vehicle(self, i: int) -> VehicleRuntime:
        """Bring up one monitored vehicle and open its telemetry/command links."""
        veh_config = self.vehicles[i]
        sysid = veh_config["sysid"]

        # Only the owning GCS spawns processes; others attach to the running one.
        procs: dict[SimProcess, Popen[bytes]] = {}
        if veh_config["owner"]:
            procs = launch_vehicle(veh_config, self.terminals, self.suppress)
            logging.info(f"Vehicle {sysid}: 👑 owner")
        else:
            logging.info(f"Vehicle {sysid}: 👀 monitor")

        # `telem_port` is this GCS's own slot in the vehicle's telemetry window.
        conn = create_udp_conn(
            base_port=veh_config["telem_port"],
            offset=0,
            mode="receiver",
            src_sysid=255,  # GCS sysid
            src_compid=190,  # GCS component id
        )
        # A monitor-only GCS gets no command channel at all: telemetry and
        # commands are separate connections, and only the owner may command
        # the vehicle (see GCSIntervention.check), so a monitor has no use for one.
        cmd_conn = None
        if veh_config["owner"]:
            # With a MITM interposed, send commands to its listener, not straight
            # to Logic.
            cmd_base = VehPort.MITM_CMD if veh_config["mitm"] else VehPort.LOGIC_CMD
            cmd_conn = create_udp_conn(
                base_port=cmd_base,
                offset=veh_config["veh_port_offset"],
                mode="sender",
                src_sysid=255,
                src_compid=190,
            )
        logging.info(f"Vehicle {sysid} connected")
        return VehicleRuntime(
            sysid=sysid, conn=conn, cmd_conn=cmd_conn, processes=procs
        )

    def _monitor_vehicle(self, sysid: int) -> bool:
        """Monitor a vehicle's mission; return True iff it completed successfully."""
        role = "👑 Owning" if self.owns[sysid] else "👀 Monitoring"
        logging.info(f"{role} Vehicle {sysid}")
        controllers = self.control.watching(sysid)
        conn = self.conns[sysid]
        # Block on telemetry no longer than the most demanding controller allows.
        timeout = poll_timeout(controllers)
        # Per-GCS folder: several GCSs may monitor the same vehicle.
        telem_logger = DataLogger(path=DATA_PATH / "gcs_msgs" / self.name, sysid=sysid)
        success = True
        try:
            while not self.stopping:
                msg = conn.recv_match(blocking=True, timeout=timeout)
                if msg is not None:
                    msg_type = msg.get_type()

                    telem_logger.write(
                        {
                            "type": "mavlink_in",
                            "msg_type": msg_type,
                            "data": msg.to_dict(),
                            "time_received": time.time(),
                        }
                    )
                    for controller in controllers:
                        controller.feed(sysid, msg)

                    if self.record_positions and msg_type == "GLOBAL_POSITION_INT":
                        pos = cast("mavlink.MAVLink_global_position_int_message", msg)
                        # lat/lon 0,0 == no EKF fix yet (would plot ~3000 km out).
                        if not (pos.lat == 0 and pos.lon == 0):
                            self.paths[sysid].append(
                                GRA.from_global_int(pos.lat, pos.lon, pos.relative_alt)
                            )

                    if msg_type == "STATUSTEXT":
                        statustext = cast("mavlink.MAVLink_statustext_message", msg)
                        if statustext.text in ("LOGIC_DONE", "LOGIC_FAILED"):
                            conn.mav.command_ack_send(
                                command=CustomCmd.LOGIC_DONE,
                                result=mavlink.MAV_RESULT_ACCEPTED,
                            )
                            success = statustext.text == "LOGIC_DONE"
                            if success:
                                logging.info(
                                    f"✅ Vehicle {sysid} completed its mission"
                                )
                            else:
                                logging.warning(
                                    f"💥 Vehicle {sysid} failed its mission (crashed)"
                                )
                            break

                for controller in controllers:
                    controller.tick(sysid)
        finally:
            telem_logger.close()
            self._remove_vehicle(sysid)
            logging.debug(f"Monitor thread finished for Vehicle {sysid}")
        return success

    def _remove_vehicle(self, sysid: int):
        """Remove vehicles from the environment."""
        role = "owner" if self.owns[sysid] else "monitor"
        self.conns[sysid].close()
        # Before dropping the runtime: it holds the processes to terminate.
        self._terminate_veh_processes(sysid)
        del self.conns[sysid]
        del self.vehruntimes[sysid]
        del self.owns[sysid]
        del self.sysids[self.sysids.index(sysid)]
        self.n_vehicles -= 1
        logging.info(f"Vehicle {sysid} ({role}) removed from GCS {self.name}")

    def _terminate_veh_processes(self, sysid: int) -> None:
        runtime = self.vehruntimes.get(sysid)
        if runtime is None:
            logging.debug(f"No runtime found for Vehicle {sysid}")
            return

        # Python processes first (they flush in parallel), then SITL and the
        # ADS-B cable they read from; each call returns as soon as all are gone.
        procs = runtime.processes
        backends = {SimProcess.ARDUPILOT, SimProcess.ADSB_SOCAT}
        terminate_groups(p.pid for role, p in procs.items() if role not in backends)
        terminate_groups(p.pid for role, p in procs.items() if role in backends)
        for proc in procs.values():
            proc.poll()  # reap our direct children
        logging.debug(f"Processes of Vehicle {sysid} terminated")


def parse_arguments() -> tuple[str, int]:
    """Parse List of GCS system IDs and GCS name."""
    parser = argparse.ArgumentParser(description="Single GCS")
    parser.add_argument(
        "--config-path",
        type=str,
        required=True,
        help="Path to the GCS configuration file (e.g. gcs_config_1.json)",
    )
    parser.add_argument(
        "--verbose",
        type=int,
        required=False,
        default=1,
        help="Verbosity level (0=silent, 1=normal, 2=debug)",
    )
    args = parser.parse_args()
    return args.config_path, args.verbose


if __name__ == "__main__":
    main()

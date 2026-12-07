"""GCS process: monitor vehicles over MAVLink, run its controllers, log trajectories."""

from __future__ import annotations

import json
import logging
import pickle
import threading
import time
from concurrent import futures
from typing import TYPE_CHECKING, cast

import pymavlink.dialects.v20.ardupilotmega as mavlink
import zmq
from pymavlink import mavutil

from simulator.clock import ClockClient, run_stepped
from simulator.clock.participants import vehicle_participants
from simulator.config import (
    DATA_PATH,
    LOGS_PATH,
    SimPort,
    VehPort,
)
from simulator.configs import parse_config_args
from simulator.control import ControllerSpec, GCSContext, poll_timeout
from simulator.helpers.connections import (
    create_udp_conn,
    create_zmq_socket,
    wait_for_ack,
)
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

    from simulator.clock.participants import ClockConfig
    from simulator.configs import GCSVehicleConfig
    from simulator.control import Controller
    from simulator.helpers.connections import MAVConnection


heartbeat_event = mavutil.periodic_event(HEARTBEAT_FREQUENCY)


def main():
    """Run a GCS instance to monitor Vehicles."""
    config_path, verbose = parse_config_args("Single GCS", "gcs_config_1.json")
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
        clock: ClockConfig | None = None,
    ) -> None:
        super().__init__()
        self.name = name
        # Seeded runs only: the conductor and this GCS's participant id.
        self.clock_config = clock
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
        self.control = GCSContext(
            self.name,
            self.gra_origin,
            self.sysids[:],
            cmd_conns,
            seeded=self.clock_config is not None,
        )
        for spec in controllers:
            self.control.add(spec)

        # Seeded runs only: the clocked monitor loop (see `_run_seeded`).
        self._clocked: _ClockedGCS | None = None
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
            if self.clock_config is not None:
                results = self._run_seeded(self.clock_config)
            elif sysids_snapshot:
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

            # A seeded run tells the Oracle by leaving the clock instead.
            if not self.stopping and self.clock_config is None:
                self._done_sock.send_string("DONE")  # type: ignore
                logging.info("DONE message sent to Oracle")
                wait_for_ack(self._done_sock, f"GCS {self.name}")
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

        if self._clocked is not None:
            self._clocked.close()
        self._done_sock.close(linger=0)
        self._ctx.term()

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
            # Seeded: Logic sends nothing until the clock starts.
            wait_hb=self.clock_config is None,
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
        telem_logger = self.start_watching(sysid)
        controllers = self.control.watching(sysid)
        conn = self.conns[sysid]
        # Block on telemetry no longer than the most demanding controller allows.
        timeout = poll_timeout(controllers)
        success = True
        try:
            while not self.stopping:
                msg = conn.recv_match(blocking=True, timeout=timeout)
                outcome = self.monitor_step(sysid, msg, controllers, telem_logger)
                if outcome is not None:
                    success = outcome
                    break
        finally:
            telem_logger.close()
            self._remove_vehicle(sysid)
            logging.debug(f"Monitor thread finished for Vehicle {sysid}")
        return success

    def start_watching(self, sysid: int) -> DataLogger:
        """Log this GCS's role for `sysid`; return its telemetry logger."""
        role = "👑 Owning" if self.owns[sysid] else "👀 Monitoring"
        logging.info(f"{role} Vehicle {sysid}")
        # Per-GCS folder: several GCSs may monitor the same vehicle.
        return DataLogger(path=DATA_PATH / "gcs_msgs" / self.name, sysid=sysid)

    def monitor_step(
        self,
        sysid: int,
        msg: mavlink.MAVLink_message | None,
        controllers: Sequence[Controller],
        telem_logger: DataLogger,
    ) -> bool | None:
        """
        One pass of a vehicle's monitor loop: `msg` (None: none came), then ticks.

        Return the mission outcome once the vehicle reports it (no tick then);
        None otherwise.
        """
        if msg is not None:
            outcome = self._handle_msg(sysid, msg, controllers, telem_logger)
            if outcome is not None:
                return outcome
        for controller in controllers:
            controller.tick(sysid)
        return None

    def _handle_msg(
        self,
        sysid: int,
        msg: mavlink.MAVLink_message,
        controllers: Sequence[Controller],
        telem_logger: DataLogger,
    ) -> bool | None:
        """
        Log, record and feed one telemetry message from vehicle `sysid`.

        Return the mission outcome (True: completed) once the vehicle reports
        LOGIC_DONE / LOGIC_FAILED, acknowledging it; None otherwise.
        """
        conn = self.conns[sysid]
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
                    logging.info(f"✅ Vehicle {sysid} completed its mission")
                else:
                    logging.warning(f"💥 Vehicle {sysid} failed its mission (crashed)")
                return success
        return None

    def _run_seeded(self, clock_config: ClockConfig) -> list[bool]:
        """Monitor every vehicle on the conductor's clock; return their outcomes."""
        clock = ClockClient(
            (clock_config["host"], clock_config["port"]),
            clock_config["pid"],
            stopping=lambda: self.stopping,
        )
        self._clocked = _ClockedGCS(self, clock)
        return self._clocked.run()

    def _remove_vehicle(self, sysid: int) -> None:
        """Remove a vehicle: close its link, stop its processes, forget it."""
        self.conns[sysid].close()
        self.terminate_veh_processes(sysid, self.vehruntimes.get(sysid))
        self.forget_vehicle(sysid)

    def forget_vehicle(self, sysid: int) -> None:
        """Drop a vehicle (link already closed) from this GCS's bookkeeping."""
        role = "owner" if self.owns[sysid] else "monitor"
        del self.conns[sysid]
        del self.vehruntimes[sysid]
        del self.owns[sysid]
        del self.sysids[self.sysids.index(sysid)]
        self.n_vehicles -= 1
        logging.info(f"Vehicle {sysid} ({role}) removed from GCS {self.name}")

    def terminate_veh_processes(
        self, sysid: int, runtime: VehicleRuntime | None
    ) -> None:
        """Stop a vehicle's processes (owner only: a monitor has none)."""
        if runtime is None:
            logging.debug(f"No runtime found for Vehicle {sysid}")
            return

        # Python processes first (they flush in parallel), then SITL, which
        # they read from; each call returns as soon as all are gone.
        procs = runtime.processes
        backends = {SimProcess.ARDUPILOT}
        terminate_groups(p.pid for role, p in procs.items() if role not in backends)
        terminate_groups(p.pid for role, p in procs.items() if role in backends)
        for proc in procs.values():
            proc.poll()  # reap our direct children
        logging.debug(f"Processes of Vehicle {sysid} terminated")


class _ClockedGCS:
    """
    The GCS's monitor loop as a `Stepped` component (seeded runs).

    One loop replaces the per-vehicle monitor threads: each clock step `drain`
    reads every vehicle's telemetry, then `act` handles it vehicle by vehicle
    (sysid order) exactly as a monitor thread would. A vehicle that reports
    done is taken off the clock right away (the owner evicts its processes)
    and removed at the next step.
    """

    def __init__(self, gcs: GCS, clock: ClockClient) -> None:
        self._gcs = gcs
        self._clock = clock
        self._inbox: dict[int, list[mavlink.MAVLink_message]] = {}
        self._telem_loggers: dict[int, DataLogger] = {}
        self._retiring: list[int] = []  # done; removed at the next step
        self._terminations: list[threading.Thread] = []  # joined in `close`
        self._results: list[bool] = []
        # Which vehicles have a MITM proxy, also on the clock (retired with them).
        self._mitm = {veh["sysid"]: veh["mitm"] for veh in gcs.vehicles}

    def run(self) -> list[bool]:
        """Step until every vehicle is done (or the GCS stops); return outcomes."""
        gcs = self._gcs
        for sysid in gcs.sysids:
            self._telem_loggers[sysid] = gcs.start_watching(sysid)
        run_stepped(
            self._clock,
            [self],
            finished=lambda: not gcs.conns and not self._retiring,
        )
        return self._results

    def drain(self) -> None:
        """Read every vehicle's pending telemetry (no sends)."""
        for sysid in sorted(self._gcs.conns):
            if sysid in self._retiring:
                continue
            conn = self._gcs.conns[sysid]
            inbox = self._inbox.setdefault(sysid, [])
            while (msg := conn.recv_match(blocking=False)) is not None:
                inbox.append(msg)

    def act(self, now_s: float) -> None:
        """Remove last step's finished vehicles, then handle the drained telemetry."""
        for sysid in self._retiring:
            self._remove(sysid)
        self._retiring.clear()

        gcs = self._gcs
        for sysid in sorted(self._inbox):
            msgs = self._inbox.pop(sysid)
            controllers = gcs.control.watching(sysid)
            # Like a monitor thread: one pass per message, or one empty pass
            # (its `recv_match` timing out) when none came this step.
            passes: list[mavlink.MAVLink_message | None] = [*msgs] or [None]
            for msg in passes:
                outcome = gcs.monitor_step(
                    sysid, msg, controllers, self._telem_loggers[sysid]
                )
                if outcome is not None:
                    self._retire(sysid, outcome)
                    break

    def _retire(self, sysid: int, success: bool) -> None:
        """Stop watching a vehicle that is done; its owner takes it off the clock."""
        self._results.append(success)
        self._telem_loggers.pop(sysid).close()
        if self._gcs.owns[sysid]:
            # Each finishes this step first (see `ClockClient.evict`).
            for pid in vehicle_participants(sysid, mitm=self._mitm[sysid]):
                self._clock.evict(pid)
        self._retiring.append(sysid)

    def _remove(self, sysid: int) -> None:
        """
        Remove a vehicle that left the clock last step.

        Its processes are terminated in the background (joined in `close`), so
        the run does not wait for them.
        """
        gcs = self._gcs
        gcs.conns[sysid].close()
        termination = threading.Thread(
            target=gcs.terminate_veh_processes,
            args=(sysid, gcs.vehruntimes.get(sysid)),
            name=f"terminate-{sysid}",
        )
        termination.start()
        self._terminations.append(termination)
        gcs.forget_vehicle(sysid)
        logging.debug(f"Monitoring finished for Vehicle {sysid}")

    def close(self) -> None:
        """Join the terminations, close the loggers left and the clock link."""
        for termination in self._terminations:
            termination.join()
        for telem_logger in self._telem_loggers.values():
            telem_logger.close()
        self._clock.close()


if __name__ == "__main__":
    main()

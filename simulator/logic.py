"""Multi-Vehicle MAVLink Logic."""

from __future__ import annotations

import argparse
import json
import logging
import time
from functools import partial
from typing import TYPE_CHECKING

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.config import DATA_PATH, LOGS_PATH, VehPort
from simulator.entities.spoof_profile import SpoofProfile
from simulator.helpers.connections import (
    MAVConnection,
    create_tcp_conn,
    create_udp_conn,
    send_heartbeat,
)
from simulator.helpers.connections.mavlink.customenums.customcmd import CustomCmd
from simulator.helpers.connections.mavlink.enums import DataStream, MsgID
from simulator.helpers.connections.mavlink.streams import (
    ask_msg,
    request_sensor_streams,
)
from simulator.helpers.coordinates import ENU, GRA
from simulator.helpers.logging.data_logger import DataLogger
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.math import connection_id
from simulator.helpers.shutdown import ManagedProcess, run_process
from simulator.params.simulation import DATA_STREAM_FREQUENCY, HEARTBEAT_FREQUENCY
from simulator.planner import Action, Plan, PlanSpec, State, Step
from simulator.runtime.vehicle.gcs_cmd_forwarder import GCSCommandForwarder
from simulator.runtime.vehicle.mav_manager import MAVLinkManager
from simulator.runtime.vehicle.rid_manager import RIDManager
from simulator.runtime.vehicle.rx_reporter import report_rid_rx

if TYPE_CHECKING:
    from collections.abc import Sequence

    from simulator.configs import LogicConfig
    from simulator.entities.riddata import RIDData
    from simulator.runtime.vehicle.state import VehicleStateP

DATA_STREAM_IDS = [
    DataStream.RAW_SENSORS,
    DataStream.EXTENDED_STATUS,
    DataStream.POSITION,
    DataStream.EXTRA1,  # Required to receive some ArduPilot custom telemetry
    DataStream.EXTRA2,
]
# TODO: Refactor this module
heartbeat_event = mavutil.periodic_event(HEARTBEAT_FREQUENCY)


def wait_for_vehicle_link(
    vehicle_state: VehicleStateP,
    timeout: float = 10.0,
) -> mavlink.MAVLink_heartbeat_message:
    """Wait until the first HEARTBEAT is received from the vehicle."""
    hb = vehicle_state.wait_for("HEARTBEAT", timeout=timeout)
    if hb is None:
        raise TimeoutError("Timed out waiting for vehicle HEARTBEAT")
    return hb


class Logic(ManagedProcess):
    """Run one vehicle's MAVLink proxy and mission loop."""

    def __init__(self, config: LogicConfig) -> None:
        super().__init__()

        # Configuration and process identity
        self.config = config
        self.sysid = config["sysid"]
        self._veh_port_offset = config["veh_port_offset"]
        self._oracle_port_offset = config["oracle_port_offset"]
        self.name = f"Logic 🧠 {self.sysid}"
        self._gcs_telem_ports: list[int] = []
        self._rid_frequency = int(config.get("rid_frequency", 5))

        # Mission state
        self.gra_origin: GRA | None = None
        self.plan: Plan | None = None
        self.rid: RIDData | None = None

        # Connections and runtime components
        self.conn: MAVConnection | None = None
        self.vehicle_state: VehicleStateP | None = None
        self._ap_conn: MAVConnection | None = None
        self._cs_conns: list[MAVConnection] = []
        self._gcs_cmd_conn: MAVConnection | None = None
        self._data_logger: DataLogger | None = None
        self._mav_mng: MAVLinkManager | None = None
        self._rid_mng: RIDManager | None = None
        self._gcs_cmd_fwd: GCSCommandForwarder | None = None

        # Lifecycle bookkeeping
        self._mav_mng_started = False
        self._gcs_cmd_fwd_started = False
        self._mission_over = False

    def run(self) -> None:
        """Initialize the vehicle runtime and execute its mission loop."""
        self._initialize()
        self._run_loop()

    def _initialize(self) -> None:
        """Create and start the vehicle's communication runtime."""
        config = self.config
        d = config["gra_origin_dict"]
        gra_origin = GRA(d["lat"], d["lon"], d["alt"])
        self.gra_origin = gra_origin
        self._gcs_telem_ports = list(config.get("gcs_telem_ports", []))
        self._rid_event = mavutil.periodic_event(self._rid_frequency)

        self._open_connections()
        self._create_managers(gra_origin)
        self._start_services()
        self._build_plan(
            gra_origin=gra_origin,
            home_heading=float(config.get("home_heading", 0.0)),
            plan_spec=PlanSpec(**config["plan_spec"]),
        )

    def _open_connections(self) -> None:
        """Open the MAVLink connections used by this vehicle's runtime."""
        config = self.config
        self._ap_conn = create_tcp_conn(
            base_port=VehPort.ARP,
            offset=self._veh_port_offset,
            role="client",
            src_sysid=connection_id(self.sysid),
            src_compid=140,
        )
        logging.debug(f"Vehicle {self.sysid}: Logic connection established")

        mitm_enabled = bool(config.get("mitm", False))
        if mitm_enabled:
            self._cs_conns.append(
                create_udp_conn(
                    base_port=VehPort.MITM_TELEM,
                    offset=self._veh_port_offset,
                    mode="sender",
                    src_sysid=1,
                    src_compid=140,
                )
            )
        else:
            for port in self._gcs_telem_ports:
                self._cs_conns.append(
                    create_udp_conn(
                        base_port=port,
                        offset=0,
                        mode="sender",
                        src_sysid=1,
                        src_compid=140,
                    )
                )
        logging.debug(
            f"Vehicle {self.sysid}: {len(self._gcs_telem_ports)} GCS connection(s) "
            f"established (mitm={mitm_enabled})"
        )

        self._gcs_cmd_conn = create_udp_conn(
            base_port=VehPort.GCS_CMD,
            offset=self._veh_port_offset,
            mode="receiver",
            src_sysid=connection_id(self.sysid),
            src_compid=140,
            wait_hb=False,
        )
        logging.debug(f"Vehicle {self.sysid}: GCS command channel open")

    def _create_managers(self, gra_origin: GRA) -> None:
        """Create logging, MAVLink, and Remote ID managers for the open links."""
        config = self.config
        ap_conn = self._ap_conn
        if ap_conn is None:
            raise RuntimeError("Vehicle MAVLink connection was not opened")

        data_logger = DataLogger(path=DATA_PATH / "msgs", sysid=self.sysid)
        self._data_logger = data_logger
        mav_mng = MAVLinkManager(
            conn=ap_conn,
            data_logger=data_logger,
            gcs_conns=self._cs_conns,
        )
        self._mav_mng = mav_mng
        self.conn = ap_conn
        self.vehicle_state = mav_mng.state
        report_rx = config.get("report_rid_rx", False)
        spoof_spec = config.get("spoof")
        spoof = SpoofProfile.from_dict(spoof_spec) if spoof_spec else None
        self._rid_mng = RIDManager(
            self.sysid,
            self._veh_port_offset,
            self._oracle_port_offset,
            gra_origin,
            data_logger=data_logger,
            spoof=spoof,
            on_reception=(
                partial(report_rid_rx, mav_manager=mav_mng) if report_rx else None
            ),
        )

    def _start_services(self) -> None:
        """Request MAVLink streams and start background communication workers."""
        ap_conn = self._ap_conn
        mav_mng = self._mav_mng
        rid_mng = self._rid_mng
        gcs_cmd_conn = self._gcs_cmd_conn
        if (
            ap_conn is None
            or mav_mng is None
            or rid_mng is None
            or gcs_cmd_conn is None
        ):
            raise RuntimeError("Logic communication runtime was not fully created")

        config = self.config
        rid_interval = int(1_000_000 / self._rid_frequency)
        ap_conn.wait_heartbeat()
        logging.debug("MAVLink connection established")
        msg = ask_msg(ap_conn, MsgID.GLOBAL_POSITION_INT, interval=rid_interval)
        mav_mng.send(msg)
        stream_msgs = request_sensor_streams(
            ap_conn,
            stream_ids=DATA_STREAM_IDS,
            rate_hz=DATA_STREAM_FREQUENCY,
        )
        for msg in stream_msgs.values():
            mav_mng.send(msg)

        mav_mng.start()
        self._mav_mng_started = True
        logging.debug(f"Vehicle {self.sysid}: MAVLink router started")
        self._gcs_cmd_fwd = GCSCommandForwarder(
            src_conn=gcs_cmd_conn,
            dst_conn=ap_conn,
        )
        self._gcs_cmd_fwd.start()
        self._gcs_cmd_fwd_started = True
        logging.debug(f"Vehicle {self.sysid}: GCS command forwarder started")

        hb = wait_for_vehicle_link(mav_mng.state, timeout=10.0)
        logging.debug(
            "Vehicle %s: first heartbeat received from system=%s component=%s",
            self.sysid,
            hb.get_srcSystem(),
            hb.get_srcComponent(),
        )
        rid_mng.start()
        if config.get("report_rid_rx", False):
            logging.info(
                f"📡 Vehicle {self.sysid}: reporting Remote ID receptions to its GCSs"
            )

    def _build_plan(
        self,
        gra_origin: GRA,
        home_heading: float,
        plan_spec: PlanSpec,
    ) -> None:
        """Build and bind the mission plan to its runtime managers."""
        mav_mng = self._mav_mng
        rid_mng = self._rid_mng
        if mav_mng is None or rid_mng is None:
            raise RuntimeError("Logic communication runtime was not fully created")

        plan = Plan.build(plan_spec)
        bind_rid_getter = getattr(plan, "bind_rid_getter", None)
        if bind_rid_getter is not None:
            bind_rid_getter(rid_mng.get_latest)
        plan.bind(gra_origin, mav_mng, home_heading)
        self.plan = plan
        logging.info(f"{self.name}: launching")

    def _run_loop(self) -> None:
        """Process telemetry and advance the mission until completion or shutdown."""
        ap_conn = self._ap_conn
        mav_mng = self._mav_mng
        rid_mng = self._rid_mng
        plan = self.plan
        if ap_conn is None or mav_mng is None or rid_mng is None or plan is None:
            raise RuntimeError("Logic mission runtime was not fully initialized")

        while not self.stopping:
            if heartbeat_event.trigger():
                send_heartbeat(ap_conn)
                for cs_conn in self._cs_conns:
                    send_heartbeat(cs_conn)
                mav_mng.report_sim_epoch()
            if self._rid_event.trigger():
                pos = mav_mng.state.get("GLOBAL_POSITION_INT")
                if pos:
                    rid_mng.update(pos.to_dict())
                if rid_mng.pending:
                    try:
                        self.rid = rid_mng.data
                        rid_mng.publish()
                    except Exception as e:
                        logging.error(f"Error sending RID data: {e}")
            if plan.state in (State.DONE, State.FAILED):
                self._mission_over = True
                data_logger = self._data_logger
                if data_logger is None:
                    raise RuntimeError("Logic data logger was not initialized")
                # Persist the flight before the owning GCS tears this process down.
                data_logger.flush()
                if self._gcs_telem_ports:
                    self.send_done_msgs(
                        self._cs_conns, success=plan.state == State.DONE
                    )
                break

            self.act()

    def act(self) -> None:
        """Perform the next step in the mission plan."""
        if self.plan is None:
            raise RuntimeError("Logic mission plan was not initialized")
        self.plan.act()
        time.sleep(0.01)

    def send_done_msgs(
        self, cs_conns: Sequence[MAVConnection], success: bool = True
    ) -> None:
        """
        Notify every monitoring GCS that the mission has ended.

        ``success`` distinguishes normal completion from a plan that ended in
        ``State.FAILED``, so the GCS can handle those outcomes differently.
        """
        text = b"LOGIC_DONE" if success else b"LOGIC_FAILED"
        done_msg = mavlink.MAVLink_statustext_message(
            severity=6 if success else 3, text=text
        )
        logging.info(f"GCS ← Logic {self.sysid}: Sending {text.decode()}")
        for cs_conn in cs_conns:
            self.send_msg_until_ack(cs_conn, done_msg, CustomCmd.LOGIC_DONE)

    def send_msg_until_ack(
        self,
        conn: MAVConnection,
        msg: mavlink.MAVLink_statustext_message,
        ack_cmd: CustomCmd,
        max_tries: float = float("inf"),
    ) -> None:
        """
        Send 'DONE' via STATUSTEXT repeatedly until receiving a COMMAND_ACK.

        Assumes `conn` is a dedicated MAVLink connection for one Vehicle.
        """
        i = 0
        while i < max_tries:
            logging.debug(f"GCS ← Vehicle {self.sysid}: Sending DONE (attempt {i + 1})")
            conn.mav.send(msg)
            start = time.time()
            while time.time() - start < 0.05:
                ack = conn.recv_match(type="COMMAND_ACK", blocking=False)
                if ack and ack.command == ack_cmd:
                    logging.info("ACK received. DONE message acknowledged")
                    return
                time.sleep(0.001)
            i += 1

        logging.warning("No ACK received after max attempts")

    @property
    def current_action(self) -> Action[Step] | None:
        """Return the current action being executed."""
        if self.plan is None:
            return None
        return self.plan.current

    @property
    def current_step(self) -> Step | None:
        """Return the current step within the current action."""
        if self.current_action is not None:
            return self.current_action.current
        return None

    @property
    def pos(self) -> ENU | None:
        """Return the current estimated position of the vehicle."""
        if self.plan is None:
            return None
        return self.plan.curr_pos

    @property
    def target_pos(self) -> ENU | None:
        """Return the current step's target position, if any."""
        if self.current_step is None:
            return None
        return self.current_step.target_pos

    @staticmethod
    def load_config(config_path: str) -> LogicConfig:
        """Load logic configuration from a JSON file."""
        with open(config_path) as f:
            logic_config: LogicConfig = json.load(f)
        return logic_config

    def close(self) -> None:
        """Flush logs and stop communication resources after the mission exits."""
        data_logger = self._data_logger
        if data_logger is not None:
            data_logger.flush()
        if self._mav_mng_started and self._mav_mng is not None:
            self._mav_mng.stop()
        elif self._ap_conn is not None:
            self._ap_conn.close()
        if self._rid_mng is not None:
            # The Oracle only expects DONE after a mission ended on its own.
            self._rid_mng.stop(report_done=self._mission_over)
        if self._gcs_cmd_fwd_started and self._gcs_cmd_fwd is not None:
            self._gcs_cmd_fwd.stop()
        elif self._gcs_cmd_conn is not None:
            self._gcs_cmd_conn.close()

        for cs_conn in self._cs_conns:
            cs_conn.close()
        if data_logger is not None:
            data_logger.close()
        logging.info(f"Vehicle {self.config['sysid']} logic stopped")


def main():
    """Entry point for the Multi-Vehicle MAVLink Logic."""
    config_path, verbose = parse_arguments()
    config = Logic.load_config(config_path)
    setup_logging(
        LOGS_PATH / "logics" / f"logic_{config['sysid']}.log",
        verbose=verbose or 1,
        console_output=True,
    )
    run_process(Logic(config))


def parse_arguments() -> tuple[str, int | None]:
    """Parse a single system ID."""
    parser = argparse.ArgumentParser(description="Single Vehicle MAVLink Logic")
    parser.add_argument(
        "--config-path",
        type=str,
        required=True,
        help="Path to the logic configuration file (e.g. logic_config_1.json)",
    )
    parser.add_argument(
        "--verbose",
        type=int,
        required=False,
        help="verbosity level (e.g. 0,1,2,3)",
    )
    args = parser.parse_args()
    return (args.config_path, args.verbose)


if __name__ == "__main__":
    main()

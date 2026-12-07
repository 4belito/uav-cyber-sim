"""Multi-Vehicle MAVLink Logic."""

from __future__ import annotations

import json
import logging
import time
from typing import TYPE_CHECKING

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.clock import ClockClient, now, run_stepped
from simulator.clock.participants import vehicle_participants
from simulator.config import LOGS_PATH, VehPort
from simulator.configs import parse_config_args
from simulator.entities.spoof_profile import SpoofProfile
from simulator.helpers.connections import (
    MAVConnection,
    create_tcp_conn,
    create_udp_conn,
)
from simulator.helpers.connections.mavlink.customenums.customcmd import CustomCmd
from simulator.helpers.connections.mavlink.enums import DataStream, MsgID
from simulator.helpers.connections.mavlink.streams import (
    ask_msg,
    request_sensor_streams,
)
from simulator.helpers.coordinates import ENU, GRA
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.math import connection_id
from simulator.helpers.shutdown import ManagedProcess, run_process
from simulator.params.simulation import DATA_STREAM_FREQUENCY, HEARTBEAT_FREQUENCY
from simulator.planner import Action, Plan, PlanSpec, State, Step
from simulator.runtime.vehicle import VehicleRuntime

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from simulator.clock.participants import ClockConfig
    from simulator.configs import LogicConfig
    from simulator.runtime.vehicle.state import VehicleStateP

DATA_STREAM_IDS = [
    DataStream.RAW_SENSORS,
    DataStream.EXTENDED_STATUS,
    DataStream.POSITION,
    DataStream.EXTRA1,  # Required to receive some ArduPilot custom telemetry
    DataStream.EXTRA2,
]
heartbeat_event = mavutil.periodic_event(HEARTBEAT_FREQUENCY)
# Seeded runs: how often (sim s) LOGIC_DONE is repeated until the owning GCS
# retires the vehicle; the same interval `send_msg_until_ack` waits for an ACK.
DONE_RESEND_S = 0.05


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

        # Connections and runtime components
        self._ap_conn: MAVConnection | None = None
        self._cs_conns: list[MAVConnection] = []
        self._gcs_cmd_conn: MAVConnection | None = None
        self._runtime: VehicleRuntime | None = None

        # Lifecycle bookkeeping
        self._mission_over = False

        # Seeded runs only (see `_run_seeded`); None in a free-running run.
        self._clock: ClockClient | None = None
        self._heartbeat_event: now.PeriodicEvent = heartbeat_event

    def run(self) -> None:
        """Initialize the vehicle runtime and execute its mission loop."""
        clock_config = self.config.get("clock")
        if clock_config is not None:
            self._run_seeded(clock_config)
            return
        self._initialize()
        self._run_loop()

    def _initialize(self) -> None:
        """Create and start the vehicle's communication runtime."""
        config = self.config
        d = config["gra_origin_dict"]
        gra_origin = GRA(d["lat"], d["lon"], d["alt"])
        self.gra_origin = gra_origin
        self._gcs_telem_ports = list(config.get("gcs_telem_ports", []))
        self._rid_event = now.periodic_event(self._rid_frequency)

        self._open_connections()
        self._create_runtime(gra_origin)
        if self._clock is None:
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
            base_port=VehPort.ARP_SERIAL0,
            offset=self._veh_port_offset,
            role="client",
            src_sysid=connection_id(self.sysid),
            src_compid=140,
            # A clock-gated SITL is silent until the clock starts.
            wait_hb=self._clock is None,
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
            base_port=VehPort.LOGIC_CMD,
            offset=self._veh_port_offset,
            mode="receiver",
            src_sysid=connection_id(self.sysid),
            src_compid=140,
            wait_hb=False,
        )
        logging.debug(f"Vehicle {self.sysid}: GCS command channel open")

    def _create_runtime(self, gra_origin: GRA) -> None:
        """Compose the communication runtime for the open links."""
        config = self.config
        autopilot_conn = self._ap_conn
        gcs_command_conn = self._gcs_cmd_conn
        if autopilot_conn is None or gcs_command_conn is None:
            raise RuntimeError("Vehicle MAVLink connection was not opened")

        report_rx = config.get("report_rid_rx", False)
        spoof_spec = config.get("spoof")
        spoof = SpoofProfile.from_dict(spoof_spec) if spoof_spec else None
        self._runtime = VehicleRuntime(
            sysid=self.sysid,
            vehicle_port_offset=self._veh_port_offset,
            oracle_port_offset=self._oracle_port_offset,
            gra_origin=gra_origin,
            autopilot_conn=autopilot_conn,
            gcs_telemetry_conns=self._cs_conns,
            gcs_command_conn=gcs_command_conn,
            spoof=spoof,
            report_rid_rx_enabled=report_rx,
        )

    def _start_services(self) -> None:
        """Request MAVLink streams and start background communication workers."""
        ap_conn = self._ap_conn
        runtime = self._runtime
        if ap_conn is None or runtime is None:
            raise RuntimeError("Logic communication runtime was not fully created")

        config = self.config
        ap_conn.wait_heartbeat()
        logging.debug("MAVLink connection established")
        self._request_streams(ap_conn, runtime)

        runtime.start()
        logging.debug(f"Vehicle {self.sysid}: communication runtime started")

        hb = wait_for_vehicle_link(runtime.mavlink.state, timeout=10.0)
        logging.debug(
            "Vehicle %s: first heartbeat received from system=%s component=%s",
            self.sysid,
            hb.get_srcSystem(),
            hb.get_srcComponent(),
        )
        if config.get("report_rid_rx", False):
            logging.info(
                f"📡 Vehicle {self.sysid}: reporting Remote ID receptions to its GCSs"
            )

    def _request_streams(self, ap_conn: MAVConnection, runtime: VehicleRuntime) -> None:
        """Ask SITL for the position (Remote ID rate) and sensor streams."""
        rid_interval = int(1_000_000 / self._rid_frequency)
        msg = ask_msg(ap_conn, MsgID.GLOBAL_POSITION_INT, interval=rid_interval)
        runtime.mavlink.send(msg)
        stream_msgs = request_sensor_streams(
            ap_conn,
            stream_ids=DATA_STREAM_IDS,
            rate_hz=DATA_STREAM_FREQUENCY,
        )
        for msg in stream_msgs.values():
            runtime.mavlink.send(msg)

    def _build_plan(
        self,
        gra_origin: GRA,
        home_heading: float,
        plan_spec: PlanSpec,
    ) -> None:
        """Build and bind the mission plan to its runtime managers."""
        runtime = self._runtime
        if runtime is None:
            raise RuntimeError("Logic communication runtime was not fully created")

        plan = Plan.build(plan_spec)
        bind_rid_getter = getattr(plan, "bind_rid_getter", None)
        if bind_rid_getter is not None:
            bind_rid_getter(runtime.remote_id.get_latest)
        plan.bind(gra_origin, runtime.mavlink, home_heading)
        self.plan = plan
        logging.info(f"{self.name}: launching")

    def _run_loop(self) -> None:
        """Process telemetry and advance the mission until completion or shutdown."""
        runtime = self._runtime
        plan = self.plan
        if runtime is None or plan is None:
            raise RuntimeError("Logic mission runtime was not fully initialized")

        while not self.stopping:
            runtime.tick(self._heartbeat_event, self._rid_event)
            if plan.state in (State.DONE, State.FAILED):
                self._mission_over = True
                # Persist the flight before the owning GCS tears this process down.
                runtime.flush()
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

    # -- seeded runs: stepped by the clock ----------------------------------

    def _run_seeded(self, clock_config: ClockConfig) -> None:
        """
        Run the mission on the conductor's clock (seeded, reproducible runs).

        The same components as `_run_loop`, minus their threads: each clock
        step `_ClockedLogic` drains SITL, the GCS command link and the Oracle's
        Remote ID relay, then handles all of it and advances the plan. Every
        timer follows sim time (`simulator.clock.now`).
        """
        clock = ClockClient(
            (clock_config["host"], clock_config["port"]),
            clock_config["pid"],
            stopping=lambda: self.stopping,
        )
        self._clock = clock
        now.install(clock)
        self._heartbeat_event = now.periodic_event(HEARTBEAT_FREQUENCY)
        self._initialize()
        runtime, plan = self._runtime, self.plan
        if runtime is None or plan is None:
            raise RuntimeError("Logic mission runtime was not fully initialized")
        runtime.remote_id.start_sync()
        runtime.remote_id.wait_sync(lambda: self.stopping)
        if self.stopping:
            return
        ap_conn = runtime.autopilot_conn
        stepped = _ClockedLogic(
            sysid=self.sysid,
            clock=clock,
            runtime=runtime,
            plan=plan,
            owned=bool(self.config.get("owned_by_gcs", False)),
            mitm=bool(self.config.get("mitm", False)),
            events=(self._heartbeat_event, self._rid_event),
            request_streams=lambda: self._request_streams(ap_conn, runtime),
            on_mission_over=self._end_mission,
        )
        run_stepped(clock, [stepped], finished=lambda: stepped.leaving)

    def _end_mission(self) -> None:
        self._mission_over = True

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
        runtime = self._runtime
        if runtime is not None:
            # The Oracle only expects DONE after a mission ended on its own; a
            # seeded run tells it by leaving the clock instead.
            runtime.remote_id.stop_sync()
            runtime.close(report_done=self._mission_over and self._clock is None)
        else:
            if self._ap_conn is not None:
                self._ap_conn.close()
            if self._gcs_cmd_conn is not None:
                self._gcs_cmd_conn.close()
            for cs_conn in self._cs_conns:
                cs_conn.close()
        if self._clock is not None:
            self._clock.close()
        logging.info(f"Vehicle {self.config['sysid']} logic stopped")


class _ClockedLogic:
    """
    One Logic process as a `Stepped` component (seeded runs).

    ACT does what one pass of `Logic._run_loop` does, in the same order, once
    SITL's first heartbeat has arrived (the free-running startup waits for it
    the same way). At the mission's end LOGIC_DONE goes to every GCS: an owned
    vehicle repeats it until its owning GCS retires it from the clock; one with
    no owner retires its own SITL and injector and leaves.
    """

    def __init__(
        self,
        sysid: int,
        clock: ClockClient,
        runtime: VehicleRuntime,
        plan: Plan,
        owned: bool,
        mitm: bool,
        events: tuple[now.PeriodicEvent, now.PeriodicEvent],
        request_streams: Callable[[], None],
        on_mission_over: Callable[[], None],
    ) -> None:
        self._sysid = sysid
        self._clock = clock
        self._runtime = runtime
        self._plan = plan
        self._owned = owned
        self._mitm = mitm
        self._heartbeat_event, self._rid_event = events
        self._request_streams = request_streams
        self._on_mission_over = on_mission_over
        self._last_act_us: int | None = None
        self._started = False  # stream requests sent, plan running
        self._done_msg: mavlink.MAVLink_statustext_message | None = None
        self._done_sent_s = 0.0
        self.leaving = False

    def drain(self) -> None:
        """Read SITL, GCS commands and relayed Remote ID; send nothing."""
        if self._last_act_us is None:
            self._runtime.remote_id.stop_sync()
        self._runtime.mavlink.drain()
        self._runtime.gcs_commands.drain()
        self._runtime.remote_id.drain(self._last_act_us)

    def act(self, now_s: float) -> None:
        """Handle the drained input, run one plan pass, end the step's links."""
        runtime = self._runtime
        runtime.mavlink.act(now_s)
        runtime.gcs_commands.act(now_s)
        runtime.remote_id.act(now_s)
        if not self._started and runtime.mavlink.state.get("HEARTBEAT") is not None:
            self._request_streams()
            self._started = True
            logging.debug(f"Vehicle {self._sysid}: first heartbeat received")
        if self._started:
            if self._done_msg is None:
                self._mission_step(now_s)
            elif now_s - self._done_sent_s >= DONE_RESEND_S:
                self._send_done(now_s)
        runtime.remote_id.mark(self._clock.now_us, closing=self.leaving)
        self._last_act_us = self._clock.now_us

    def _mission_step(self, now_s: float) -> None:
        runtime, plan = self._runtime, self._plan
        runtime.tick(self._heartbeat_event, self._rid_event)
        if plan.state not in (State.DONE, State.FAILED):
            plan.act()
            return
        self._on_mission_over()
        runtime.flush()
        success = plan.state == State.DONE
        text = b"LOGIC_DONE" if success else b"LOGIC_FAILED"
        self._done_msg = mavlink.MAVLink_statustext_message(
            severity=6 if success else 3, text=text
        )
        logging.info(f"GCS ← Logic {self._sysid}: Sending {text.decode()}")
        self._send_done(now_s)
        if not self._owned:
            # No GCS will retire this vehicle: take its other processes off the
            # clock, then leave it too.
            for pid in vehicle_participants(self._sysid, mitm=self._mitm):
                if pid != self._clock.pid:
                    self._clock.evict(pid)
            self.leaving = True

    def _send_done(self, now_s: float) -> None:
        if self._done_msg is None:
            return
        for cs_conn in self._runtime.gcs_telemetry_conns:
            cs_conn.mav.send(self._done_msg)
        self._done_sent_s = now_s


def main():
    """Entry point for the Multi-Vehicle MAVLink Logic."""
    config_path, verbose = parse_config_args(
        description="Single Vehicle MAVLink Logic", config_example="logic_config_1.json"
    )
    config = Logic.load_config(config_path)
    setup_logging(
        LOGS_PATH / "logics" / f"logic_{config['sysid']}.log",
        verbose=verbose or 1,
        console_output=True,
    )
    run_process(Logic(config))


if __name__ == "__main__":
    main()

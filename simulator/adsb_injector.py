#!/usr/bin/env python3
"""
ADS-B Injector for ArduPilot SITL (device adapter).

This module behaves like a real ADS-B receiver:
- subscribes to ADSBBeacon objects published by the vehicle's Logic process
  (ZMQ, `VehPort.LOGIC_ADSB`), which builds them from received Remote IDs
- converts them to MAVLink ADSB_VEHICLE messages
- injects them into ArduPilot via a serial port

It does NOT generate traffic and does NOT know about Remote ID.

In a seeded run (`--clock`) it is stepped by the conductor instead: beacons are
read once per clock step, and SITL's SERIAL5 connects to it over TCP
(`VehPort.ADSB_SERIAL5`) rather than through the socat PTY pair.
"""

from __future__ import annotations

import argparse
import json
import logging
import time
from typing import TYPE_CHECKING

import zmq

from simulator.clock import ClockClient, now, run_stepped
from simulator.clock.zmq_link import EpochReceiver
from simulator.config import LOGS_PATH, VehPort
from simulator.helpers.connections import create_zmq_socket
from simulator.helpers.connections.mavlink.conn import connect, send_heartbeat
from simulator.helpers.connections.mavlink.enums import Autopilot, State, Type
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.shutdown import ManagedProcess, run_process

if TYPE_CHECKING:
    from simulator.clock.participants import ClockConfig
    from simulator.entities.adsb import ADSBBeacon
    from simulator.helpers.connections.mavlink.customtypes.mavconn import MAVConnection


# MAVLink ADS-B constants
ADSB_ALTITUDE_TYPE_GEOMETRIC = 1
ADSB_EMITTER_TYPE_UAV = 14

ADSB_FLAGS_VALID_COORDS = 1
ADSB_FLAGS_VALID_ALTITUDE = 2
ADSB_FLAGS_VALID_HEADING = 4
ADSB_FLAGS_VALID_VELOCITY = 8
ADSB_FLAGS_VALID_CALLSIGN = 16
ADSB_FLAGS_SIMULATED = 64
ADSB_FLAGS_VERTICAL_VELOCITY_VALID = 128

HEARTBEAT_PERIOD_S = 1.0


# ADS-B injector
class ADSBInjector(ManagedProcess):
    """ADS-B device adapter: ZMQ ADSBBeacon -> MAVLink ADSB_VEHICLE -> serial."""

    def __init__(
        self,
        sysid: int,
        baudrate: int,
        port_offset: int,
        clock: ClockConfig | None = None,
    ):
        super().__init__()
        self.sysid = sysid
        self.clock_config = clock
        self.uart = f"/tmp/adsb_{sysid}_injector"
        self.baudrate = baudrate
        self.port_offset = port_offset

        self.conn: MAVConnection | None = None
        self.mav = None

        # ZMQ subscriber: ADSBBeacons from Logic (LOGIC_ADSB)
        self.ctx = zmq.Context()
        self.beacon_sub = create_zmq_socket(
            self.ctx,
            zmq.SUB,
            VehPort.LOGIC_ADSB,
            port_offset,
        )

    # Lifecycle
    def connect(self) -> None:
        """Open serial connection to ArduPilot."""
        logging.debug(f"[ADSB] Connecting to {self.uart} @ {self.baudrate} baud")

        self.conn = connect(
            self.uart,
            baud=self.baudrate,
            src_sysid=1,
            src_compid=156,  # MAV_COMP_ID_ADSB
        )
        self.mav = self.conn.mav
        logging.debug("[ADSB] Connected")

    def run(self) -> None:
        """Forward Logic's beacons to ArduPilot until asked to stop."""
        if self.clock_config is not None:
            self._run_seeded(self.clock_config)
            return
        self.connect()
        last_heartbeat = 0.0
        while not self.stopping:
            now = time.time()
            if now - last_heartbeat > HEARTBEAT_PERIOD_S:
                self.send_heartbeat()
                last_heartbeat = now
            try:
                beacon: ADSBBeacon = self.beacon_sub.recv_pyobj()
                self.send_adsb_vehicle(beacon)
            except zmq.Again:
                pass  # recv timeout: re-check `stopping`
        logging.debug("[ADSB] Stopping")

    def _run_seeded(self, clock_config: ClockConfig) -> None:
        """
        Forward beacons once per clock step (seeded, reproducible runs).

        Listen before joining the clock: SITL opens SERIAL5 only once the
        clock runs, which needs this process joined. Its connection is then
        accepted by the first `drain` after it, at the same step every run.
        """
        self.conn = connect(
            f"tcpin:127.0.0.1:{VehPort.ADSB_SERIAL5 + self.port_offset}",
            src_sysid=1,
            src_compid=156,  # MAV_COMP_ID_ADSB
        )
        self.mav = self.conn.mav
        beacons: EpochReceiver[ADSBBeacon] = EpochReceiver(
            self.beacon_sub, f"ADS-B in {self.sysid}"
        )
        beacons.wait_sync(lambda: self.stopping)
        if self.stopping:
            return
        clock = ClockClient(
            (clock_config["host"], clock_config["port"]),
            clock_config["pid"],
            stopping=lambda: self.stopping,
        )
        now.install(clock)
        try:
            run_stepped(clock, [_ClockedInjector(self, clock, beacons)])
        finally:
            clock.close()

    def close(self) -> None:
        """Clean up connections."""
        if self.conn:
            self.conn.close()
        self.beacon_sub.close(linger=0)
        self.ctx.term()

    def send_heartbeat(self) -> None:
        """Identify as an ADS-B peripheral."""
        assert self.conn is not None
        send_heartbeat(
            self.conn,
            sys_type=Type.ADSB,
            autopilot=Autopilot.INVALID,
            base_mode=0,
            custom_mode=0,
            system_status=State.ACTIVE,
        )

    def send_adsb_vehicle(self, beacon: ADSBBeacon) -> None:
        """Convert ADSBBeacon -> MAVLink ADSB_VEHICLE."""
        assert self.mav is not None

        self.mav.adsb_vehicle_send(
            ICAO_address=beacon.icao,
            lat=int(beacon.lat_deg * 1e7),
            lon=int(beacon.lon_deg * 1e7),
            altitude_type=ADSB_ALTITUDE_TYPE_GEOMETRIC,
            altitude=int(beacon.alt_m * 1000),
            heading=int(beacon.heading_deg * 100) % 36000,
            hor_velocity=int(beacon.hor_speed_mps * 100),
            ver_velocity=int(beacon.ver_speed_mps * 100),
            callsign=beacon.callsign[:8].ljust(8).encode("ascii"),
            emitter_type=ADSB_EMITTER_TYPE_UAV,
            tslc=0,
            flags=(
                ADSB_FLAGS_VALID_COORDS
                | ADSB_FLAGS_VALID_ALTITUDE
                | ADSB_FLAGS_VALID_HEADING
                | ADSB_FLAGS_VALID_VELOCITY
                | ADSB_FLAGS_VALID_CALLSIGN
                | ADSB_FLAGS_SIMULATED
                | ADSB_FLAGS_VERTICAL_VELOCITY_VALID
            ),
            squawk=1200,
        )


class _ClockedInjector:
    """The injector as a `Stepped` component (seeded runs)."""

    def __init__(
        self,
        injector: ADSBInjector,
        clock: ClockClient,
        beacons: EpochReceiver[ADSBBeacon],
    ) -> None:
        self._injector = injector
        self._clock = clock
        self._beacons = beacons
        self._inbox: list[ADSBBeacon] = []
        self._last_act_us: int | None = None
        self._last_heartbeat_s: float | None = None

    def drain(self) -> None:
        """
        Read the beacons Logic sent in its last ACT; discard SITL's output.

        Reading also accepts SITL's connection once it is there; until then
        `send_adsb_vehicle` sends nothing, as a receiver with no cable would.
        """
        conn = self._injector.conn
        while conn is not None and conn.recv_match(blocking=False) is not None:
            pass
        self._inbox.extend(self._beacons.drain(self._last_act_us))

    def act(self, now_s: float) -> None:
        """Send the heartbeat when due, then every beacon drained."""
        last = self._last_heartbeat_s
        if last is None or now_s - last > HEARTBEAT_PERIOD_S:
            self._injector.send_heartbeat()
            self._last_heartbeat_s = now_s
        inbox, self._inbox = self._inbox, []
        for beacon in inbox:
            self._injector.send_adsb_vehicle(beacon)
        self._last_act_us = self._clock.now_us


def main() -> None:
    """Run the ADS-B injector."""
    parser = argparse.ArgumentParser(description="ADS-B injector (Logic-fed)")
    parser.add_argument(
        "--sysid",
        type=int,
        required=True,
        help="System ID for the ADS-B injector",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=57600,
        help="Serial baudrate (default: 57600)",
    )
    parser.add_argument(
        "--port-offset",
        type=int,
        required=True,
        help="Port offset used for the ZMQ LOGIC_ADSB socket",
    )

    parser.add_argument(
        "--clock",
        type=str,
        default=None,
        help="Seeded runs only: the ClockConfig as JSON",
    )

    parser.add_argument(
        "--verbose",
        type=int,
        required=False,
        help="verbosity level (e.g. 0,1,2,3)",
    )

    args = parser.parse_args()

    setup_logging(
        LOGS_PATH / "adsb_injectors" / f"adsb_injector_{args.sysid}.logs",
        verbose=args.verbose,
        console_output=True,
    )

    injector = ADSBInjector(
        sysid=args.sysid,
        baudrate=args.baud,
        port_offset=args.port_offset,
        clock=json.loads(args.clock) if args.clock else None,
    )

    run_process(injector)


if __name__ == "__main__":
    main()

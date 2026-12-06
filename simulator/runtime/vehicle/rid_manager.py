"""Remote ID helper class."""

from __future__ import annotations

import copy
import logging
import math
import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, cast

import zmq

from simulator.clock.zmq_link import EpochReceiver, EpochSender
from simulator.config import SimPort, VehPort
from simulator.entities.riddata import RIDData, RIDFrame, RIDReception
from simulator.helpers.connections import create_zmq_socket, wait_for_ack
from simulator.helpers.connections.mavlink.streams import make_json_safe
from simulator.helpers.coordinates import ENU, GRA
from simulator.runtime.vehicle.adsb_conversion import rid_to_adsb_beacon

if TYPE_CHECKING:
    from collections.abc import Callable

    from simulator.entities.spoof_profile import SpoofProfile
    from simulator.helpers.logging.data_logger import DataLogger


@dataclass(frozen=True)
class _ClockedLinks:
    """The RID manager's sockets as stepped links (seeded runs)."""

    rid_out: EpochSender
    adsb_out: EpochSender
    rid_in: EpochReceiver[RIDReception]


class RIDManager:
    """
    Manage Remote ID (RID) state, communication, and data collection for a single UAV.

    Responsibilities:
        - Maintain latest RID state derived from MAVLink telemetry
        - Publish RID data to the Oracle
        - Receive RID data from nearby UAVs
        - Forward received RID as ADS-B beacons
        - Hand each `RIDReception` to `on_reception`, if given
        - Record RID input/output streams for dataset generation
    """

    def __init__(
        self,
        sysid: int,
        port_offset: int,
        orc_port_offset: int,
        gra_origin: GRA,
        data_logger: DataLogger | None = None,
        spoof: SpoofProfile | None = None,
        on_reception: Callable[[RIDReception], None] | None = None,
    ) -> None:
        self.gra_origin = gra_origin
        self.sysid = sysid
        self.data: RIDData | None = None
        # Called from the receive thread with every beacon heard.
        self.on_reception = on_reception
        self._latest: dict[int, RIDData] = {}
        self._lock = threading.Lock()  # protects self.data and self.pending
        self._stop = threading.Event()
        self.pending = False  # whether there is new data to publish

        # `SpoofProfile` (or None). Its keyframe times run against the vehicle
        # boot clock fed in via `update`, so the schedule tracks the flight under
        # any `speedup`; `_veh_t0` anchors it at the first fix.
        self.spoof = spoof
        self._veh_now: float | None = None
        self._veh_t0: float | None = None

        # ZMQ
        self._ctx = zmq.Context()
        self._in_sock = create_zmq_socket(
            self._ctx, zmq.SUB, VehPort.ORC_RID, port_offset
        )
        self._out_sock = create_zmq_socket(
            self._ctx, zmq.PUB, VehPort.LOGIC_RID, port_offset
        )

        self._adsb_out_sock = create_zmq_socket(
            self._ctx,
            zmq.PUB,
            VehPort.LOGIC_ADSB,
            port_offset,
        )

        self._done_sock = create_zmq_socket(
            self._ctx,
            zmq.DEALER,
            SimPort.ORC_DONE,
            offset=orc_port_offset,
            timeout=-1,
            identity=f"log-{self.sysid}".encode(),
        )

        # Background threads
        self._threads: list[threading.Thread] = []

        # Seeded runs only (built by `start_sync`): the same sockets, flushed
        # at every clock step.
        self._links: _ClockedLinks | None = None
        self._inbox: list[RIDReception] = []

        # Dataset log (JSONL)
        self.logger = data_logger

    def start(self) -> None:
        """Start background threads for receiving RID data."""
        self._threads = [
            threading.Thread(target=self._receive, args=(self._in_sock,)),
        ]
        for t in self._threads:
            t.start()

    def stop(self, report_done: bool = True) -> None:
        """
        Stop background threads and close all resources.

        With `report_done` (a mission that ended on its own) the Oracle is told
        this vehicle is done and its ACK awaited. A shutdown by signal passes
        False: the Oracle is already winding down and no ACK would come.
        """
        self._stop.set()

        for t in self._threads:
            t.join()

        if report_done:
            self._done_sock.send_string("DONE")  # type: ignore
            wait_for_ack(self._done_sock, f"RID {self.sysid}")
        self._in_sock.close(linger=0)
        self._out_sock.close(linger=0)
        self._adsb_out_sock.close(linger=0)
        self._done_sock.close(linger=0)
        self._ctx.term()

    def update(self, payload: dict[str, str | float | int]) -> None:
        """Update internal RID state from MAVLink-derived payload."""
        rid = self._build_rid(payload)
        boot_ms = payload.get("time_boot_ms")
        with self._lock:
            self.data = rid
            self.pending = True
            if boot_ms is not None:
                self._veh_now = float(boot_ms) / 1000.0
                if self._veh_t0 is None:
                    self._veh_t0 = self._veh_now

    def publish(self) -> None:
        """Send current RID snapshot to the oracle, wrapped in a `RIDFrame`."""
        send_data: RIDData | None = None
        with self._lock:
            if self.pending and self.data is not None:
                send_data = self.data
                fake_pos = (
                    self.spoof.position_at(self._veh_now - (self._veh_t0 or 0.0))
                    if self.spoof is not None and self._veh_now is not None
                    else None
                )
                if fake_pos is not None:
                    send_data = copy.copy(self.data)
                    send_data.enu_pos = fake_pos
                    # Neighbours build ADS-B from gra_pos, so spoof it too.
                    send_data.gra_pos = self.gra_origin.to_abs(fake_pos)
                    logging.debug(f"SEND FAKE DATA RID({self.sysid}): {send_data}")
                else:
                    logging.debug(f"SEND DATA RID({self.sysid}): {send_data}")

                # The true position and velocity ride along for the Oracle's
                # channel model (RSSI, Doppler); it strips them before relaying.
                frame = RIDFrame(
                    beacon=send_data,
                    true_enu_pos=self.data.enu_pos,
                    true_enu_vel=self.data.enu_vel,
                )
                self._out_sock.send_pyobj(frame)  # type: ignore
                self.pending = False
        if self.logger and send_data is not None:
            self.logger.write(
                {
                    "type": "rid_out",
                    "data": make_json_safe(send_data.to_dict()),
                }
            )

    def get_latest(self, sysid: int) -> RIDData | None:
        """Return the most recently received RID for a given sysid."""
        return self._latest.get(sysid)

    def _receive(self, sock: zmq.Socket[bytes]) -> None:
        """Continuously receive RID data from nearby UAVs."""
        while not self._stop.is_set():
            try:
                reception: RIDReception = sock.recv_pyobj()  # type: ignore
                self._handle_reception(reception)
            except zmq.Again:
                time.sleep(0.001)
                continue
            except Exception as e:
                logging.error(f"RID receiver error: {e}")

    def _handle_reception(self, reception: RIDReception) -> None:
        """Keep one received beacon, pass it to ADS-B and `on_reception`, log it."""
        rid = reception.beacon
        self._latest[rid.sysid] = rid
        logging.debug(f"Uav {self.sysid} received RID: {rid.sysid}")
        beacon = rid_to_adsb_beacon(rid)
        self._adsb_out_sock.send_pyobj(beacon)  # type: ignore
        if self.on_reception is not None:
            self.on_reception(reception)

        if self.logger:
            self.logger.write(
                {
                    "type": "rid_in",
                    "other_sysid": rid.sysid,
                    "data": make_json_safe(reception.to_dict()),
                }
            )

    # -- seeded runs: stepped by the clock instead of threads ------------------

    def start_sync(self) -> None:
        """Before the clock: let subscribers prove their subscriptions are live."""
        links = self._clocked()
        links.rid_out.start_sync()
        links.adsb_out.start_sync()

    def wait_sync(self, stopping: Callable[[], bool]) -> bool:
        """Before the clock: block until the Oracle's relay is heard (True)."""
        return self._clocked().rid_in.wait_sync(stopping)

    def stop_sync(self) -> None:
        """At the first step: the sockets are the step loop's alone from now on."""
        if self._links is not None:
            self._links.rid_out.stop_sync()
            self._links.adsb_out.stop_sync()

    def drain(self, prev_act_us: int | None) -> None:
        """Read every beacon the Oracle relayed up to its last ACT."""
        self._inbox.extend(self._clocked().rid_in.drain(prev_act_us))

    def act(self, now_s: float) -> None:
        """Handle what `drain` read, as the receive thread would have."""
        inbox, self._inbox = self._inbox, []
        for reception in inbox:
            try:
                self._handle_reception(reception)
            except Exception as e:
                logging.error(f"RID receiver error: {e}")

    def mark(self, now_us: int, closing: bool = False) -> None:
        """End this ACT on both outgoing links (`closing`: and close them)."""
        links = self._clocked()
        for sender in (links.rid_out, links.adsb_out):
            sender.mark(now_us)
            if closing:
                sender.close_link(now_us)

    def _clocked(self) -> _ClockedLinks:
        """Return the stepped links, building them on first use."""
        if self._links is None:
            self._links = _ClockedLinks(
                rid_out=EpochSender(self._out_sock),
                adsb_out=EpochSender(self._adsb_out_sock),
                rid_in=EpochReceiver(self._in_sock, f"RID in {self.sysid}"),
            )
        return self._links

    def _build_rid(self, payload: dict[str, str | float | int]) -> RIDData:
        lat = cast("int", payload.get("lat"))
        lon = cast("int", payload.get("lon"))
        alt = cast("int", payload.get("alt"))
        vx = cast("int", payload.get("vx")) / 100
        vy = cast("int", payload.get("vy")) / 100
        vz = cast("int", payload.get("vz")) / 100
        rel_alt = cast("int", payload.get("relative_alt"))
        hdg = cast("int", payload.get("hdg")) / 100.0

        gra = GRA.from_global_int(lat, lon, alt)
        enu_pos = self.gra_origin.to_rel(gra)
        enu_vel = ENU.from_ned(vx, vy, vz)

        ve, vn, vu = enu_vel

        speed = math.sqrt(ve**2 + vn**2 + vu**2)
        cog = (math.degrees(math.atan2(ve, vn)) + 360) % 360
        ele = (math.degrees(math.atan2(vu, vn)) + 360) % 360

        boot_ms = payload.get("time_boot_ms")
        return RIDData(
            sysid=self.sysid,
            gra_pos=gra,
            enu_pos=enu_pos,
            enu_vel=enu_vel,
            speed=speed,
            cog=cog,
            ele=ele,
            rel_alt=rel_alt,
            hdg=hdg,
            # Vehicle boot clock (sim seconds) for freshness checks.
            last_update=float(boot_ms) / 1000.0 if boot_ms is not None else 0.0,
        )

"""
One-way MAVLink relay from SITL to QGroundControl.

QGroundControl only watches, so nothing it does can change a run (and a seeded
run stays reproducible). Each vehicle's SITL keeps its SERIAL1 as a TCP listener
(`ARP_SERIAL1`); this relay reads it and forwards every whole MAVLink packet to
QGC as one UDP datagram, from one socket per vehicle, as a SITL `udpclient`
link would.

Nothing is ever written back to SITL: whatever QGC sends (heartbeats, stream,
parameter and mission requests, commands) is dropped, so QGC cannot change
what the simulation does or when. The relay answers two reads itself, and
SITL never sees either:

- the mission download, from the plan's mission file (the same items Logic
  uploads), so QGC still draws the waypoints;
- the parameter download, from a snapshot of the parameters the same SITL
  build boots with (`param_snapshot`), with each vehicle's own `MAV_SYSID`.
  QGC needs them: it downloads the mission only once its parameter download
  ends, and from them it judges whether the vehicle is set up (with too few it
  opens "Vehicle Setup" instead of the map). The relay keeps that copy
  current: ArduPilot announces every parameter it saves (`PARAM_VALUE`) on
  its active links, which include SERIAL1 because SITL is started with
  `--active-serial 1` (it would otherwise count as active only after receiving
  something). Each announcement passing through updates the copy, so QGC's
  later re-reads get the current value.

Everything else QGC asks of the vehicle is refused at once, as SITL never
answers it: commands (`COMMAND_LONG`/`COMMAND_INT`) get a `COMMAND_ACK`
`MAV_RESULT_UNSUPPORTED`, and MAVLink FTP requests a "file not found" NAK.
QGC's connect sequence (autopilot version, available modes, component
information, then the parameter file over FTP) asks those before the
parameters and the mission; left unanswered, each waits out its retries and
the mission arrives ~30 s after connecting. QGC clears its flight trail when a
mission download completes, so by then the takeoff would be erased. Refused,
QGC takes the same fallbacks as on a timeout, within a second.
"""

from __future__ import annotations

import copy
import logging
import selectors
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from simulator.planner.actions.upload_mission import mission_item_to_int
from simulator.visualizer.QGroundControl.param_snapshot import ParamValue

if TYPE_CHECKING:
    from collections.abc import Mapping, Sequence

    from pymavlink.dialects.v20.ardupilotmega import (
        MAVLink_mission_item_message as ItemMsg,
    )


RECONNECT_S = 0.5  # wait between connection attempts to a SITL's SERIAL1
SELECT_S = 0.2  # longest the relay blocks before checking for stop/reconnects
PARAM_BURST = 32  # PARAM_VALUEs sent per loop pass (paced: QGC's buffer is finite)
PARAM_PAUSE_S = 0.005  # loop wait while a parameter list is being sent
MISSION = mavlink2.MAV_MISSION_TYPE_MISSION
AUTOPILOT_COMPID = 1
# MAVLink FTP (payload header: seq u16, session, opcode, size, req_opcode, ...)
FTP_PAYLOAD_LEN = 251
FTP_RSP_NAK = 129
FTP_ERR_FILE_NOT_FOUND = 10
FTP_DATA_OFFSET = 12  # data[] follows the 12-byte header


def _ftp_not_found(request: Sequence[int]) -> list[int]:
    """Return the FTP NAK "file not found" payload answering `request`."""
    seq = (request[0] | request[1] << 8) + 1  # a reply is one past the request
    nak = [0] * FTP_PAYLOAD_LEN
    nak[0], nak[1] = seq & 0xFF, (seq >> 8) & 0xFF
    nak[2] = request[2]  # session
    nak[3] = FTP_RSP_NAK  # opcode
    nak[4] = 1  # size: the error code alone
    nak[5] = request[3]  # req_opcode: the request's opcode
    nak[FTP_DATA_OFFSET] = FTP_ERR_FILE_NOT_FOUND
    return nak


def _parser(srcsystem: int) -> mavlink2.MAVLink:
    """Return a robust MAVLink2 parser/encoder speaking as `srcsystem`."""
    mav = mavlink2.MAVLink(None, srcSystem=srcsystem, srcComponent=AUTOPILOT_COMPID)
    mav.robust_parsing = True
    return mav


@dataclass
class RelayLink:
    """One vehicle's relay state: SITL's SERIAL1 in, QGC's UDP port out."""

    sysid: int
    sitl_addr: tuple[str, int]
    items: Sequence[ItemMsg]
    params: list[ParamValue]
    udp: socket.socket = field(init=False)
    param_index: dict[str, int] = field(init=False)  # name -> index in `params`
    params_due: deque[int] = field(default_factory=deque[int])  # to send
    tcp: socket.socket | None = None
    next_try_s: float = 0.0
    from_sitl: mavlink2.MAVLink = field(init=False)
    from_qgc: mavlink2.MAVLink = field(init=False)

    def __post_init__(self) -> None:
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.setblocking(False)
        self.from_sitl = _parser(self.sysid)
        self.from_qgc = _parser(self.sysid)  # also encodes the relay's answers
        self.param_index = {p.name: i for i, p in enumerate(self.params)}


@dataclass
class RelayStats:
    """What the relay did, logged when it stops."""

    forwarded: int = 0  # packets SITL -> QGC
    from_qgc: int = 0  # packets QGC sent (none reach SITL)
    answered: int = 0  # mission/parameter reads the relay answered itself


class ViewerRelay:
    """
    Forward each vehicle's SERIAL1 to QGC; drop all QGC input.

    A finished run leaves its relay up (as it leaves QGC up), so starting a
    new one stops the previous: there is one QGC per machine (fixed port), and
    an old relay would otherwise reconnect to the next run's SITLs.
    """

    _active: ViewerRelay | None = None
    _active_lock = threading.Lock()

    def __init__(
        self,
        links: Mapping[int, tuple[int, Sequence[ItemMsg], Sequence[ParamValue]]],
        qgc_addr: tuple[str, int],
    ) -> None:
        """
        Prepare one link per vehicle.

        `links` maps the vehicle's MAVLink system id (`connection_id`) ->
        (SITL SERIAL1 TCP port, mission items, empty when the vehicle flies no
        uploaded mission, parameters to show QGC, this vehicle's own values).
        """
        self.qgc_addr = qgc_addr
        self.links = [
            RelayLink(sysid, ("127.0.0.1", port), items, list(params))
            for sysid, (port, items, params) in sorted(links.items())
        ]
        self.stats = RelayStats()
        self._stop = threading.Event()
        self._selector = selectors.DefaultSelector()
        self._thread = threading.Thread(target=self._run, name="qgc-relay", daemon=True)

    def start(self) -> None:
        """Start relaying in a background thread (stopping any previous relay)."""
        with ViewerRelay._active_lock:
            previous, ViewerRelay._active = ViewerRelay._active, self
        if previous is not None:
            previous.stop()
        for link in self.links:
            self._selector.register(link.udp, selectors.EVENT_READ, link)
        self._thread.start()

    def stop(self) -> None:
        """Stop the thread, close every socket and log what was relayed."""
        with ViewerRelay._active_lock:
            if ViewerRelay._active is self:
                ViewerRelay._active = None
        if self._stop.is_set():
            return
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
        for link in self.links:
            self._disconnect(link)
            link.udp.close()
        self._selector.close()
        logging.info(
            f"🗺️  QGC relay: {self.stats.forwarded} packets to QGC, "
            f"{self.stats.from_qgc} from QGC dropped before SITL "
            f"({self.stats.answered} mission/parameter reads answered by the relay)"
        )

    def _run(self) -> None:
        while not self._stop.is_set():
            self._connect_pending()
            sending = self._send_params()
            wait = PARAM_PAUSE_S if sending else SELECT_S
            for key, _ in self._selector.select(timeout=wait):
                link: RelayLink = key.data
                if key.fileobj is link.udp:
                    self._from_qgc(link)
                else:
                    self._from_sitl(link)

    def _send_params(self) -> bool:
        """Send the next burst of each requested list; True while any is left."""
        left = False
        for link in self.links:
            for _ in range(min(PARAM_BURST, len(link.params_due))):
                self._send_param(link, link.params_due.popleft())
            left |= bool(link.params_due)
        return left

    def _send_param(self, link: RelayLink, index: int) -> None:
        p = link.params[index]
        mav = link.from_qgc
        reply = mav.param_value_encode(
            p.name.encode(), p.value, p.ptype, len(link.params), index
        )
        self._send(link, bytes(reply.pack(mav)))

    def _connect_pending(self) -> None:
        """Try to reach the SITLs whose SERIAL1 is not connected yet."""
        now = time.monotonic()
        for link in self.links:
            if link.tcp is not None or now < link.next_try_s:
                continue
            link.next_try_s = now + RECONNECT_S
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(RECONNECT_S)
            try:
                sock.connect(link.sitl_addr)
            except OSError:
                sock.close()
                continue
            sock.setblocking(False)
            link.tcp = sock
            link.from_sitl = _parser(link.sysid)  # a fresh stream: fresh parser
            self._selector.register(sock, selectors.EVENT_READ, link)
            logging.debug(f"🗺️  QGC relay: vehicle {link.sysid} SERIAL1 connected")

    def _disconnect(self, link: RelayLink) -> None:
        if link.tcp is None:
            return
        try:
            self._selector.unregister(link.tcp)
        except (KeyError, ValueError):
            pass
        link.tcp.close()
        link.tcp = None

    def _from_sitl(self, link: RelayLink) -> None:
        """Forward each whole packet SITL sent as one datagram to QGC."""
        if link.tcp is None:
            return
        try:
            data = link.tcp.recv(65536)
        except BlockingIOError:
            return
        except OSError:
            data = b""
        if not data:  # SITL closed SERIAL1 (vehicle gone); retry later
            self._disconnect(link)
            return
        for msg in link.from_sitl.parse_buffer(data) or []:
            if msg.get_type() == "BAD_DATA":
                continue
            if isinstance(msg, mavlink2.MAVLink_param_value_message):
                self._track_param(link, msg)
            self._send(link, bytes(msg.get_msgbuf()))
            self.stats.forwarded += 1

    @staticmethod
    def _track_param(
        link: RelayLink, msg: mavlink2.MAVLink_param_value_message
    ) -> None:
        """Keep the relay's copy current with a value ArduPilot announced."""
        name = str(msg.param_id)
        index = link.param_index.get(name)
        if index is None:  # e.g. enabled by a change: append, as a new entry
            index = len(link.params)
            link.param_index[name] = index
            link.params.append(ParamValue(name, 0.0, 0))
        link.params[index] = ParamValue(
            name, float(msg.param_value), int(msg.param_type)
        )

    def _from_qgc(self, link: RelayLink) -> None:
        """Read what QGC sent; answer or refuse it (see `_answer`), never forward."""
        try:
            data = link.udp.recv(65536)
        except OSError:
            return
        for msg in link.from_qgc.parse_buffer(data) or []:
            if msg.get_type() == "BAD_DATA":
                continue
            self.stats.from_qgc += 1
            self._answer(link, msg)

    def _answer(self, link: RelayLink, msg: mavlink2.MAVLink_message) -> None:
        """Answer QGC's mission and parameter downloads, refuse the rest."""
        mav = link.from_qgc
        src, srccomp = msg.get_srcSystem(), msg.get_srcComponent()
        if isinstance(
            msg,
            (
                mavlink2.MAVLink_command_long_message,
                mavlink2.MAVLink_command_int_message,
            ),
        ):
            if msg.target_system != link.sysid:
                return
            reply = mav.command_ack_encode(
                msg.command,
                mavlink2.MAV_RESULT_UNSUPPORTED,
                target_system=src,
                target_component=srccomp,
            )
            self._send(link, bytes(reply.pack(mav)))
            return
        if isinstance(msg, mavlink2.MAVLink_file_transfer_protocol_message):
            if msg.target_system != link.sysid:
                return
            reply = mav.file_transfer_protocol_encode(
                0, src, srccomp, _ftp_not_found(list(msg.payload))
            )
            self._send(link, bytes(reply.pack(mav)))
            return
        if isinstance(msg, mavlink2.MAVLink_param_request_list_message):
            if msg.target_system == link.sysid and link.params:
                link.params_due = deque(range(len(link.params)))
                self.stats.answered += 1
            return
        if isinstance(msg, mavlink2.MAVLink_param_request_read_message):
            if msg.target_system == link.sysid:
                index = self._param_index(link, msg.param_index, msg.param_id)
                if index is not None:
                    self._send_param(link, index)
                    self.stats.answered += 1
            return
        if isinstance(msg, mavlink2.MAVLink_mission_request_list_message):
            if msg.target_system != link.sysid:
                return
            count = len(link.items) if msg.mission_type == MISSION else 0
            reply = mav.mission_count_encode(src, srccomp, count, msg.mission_type)
        elif isinstance(
            msg,
            (
                mavlink2.MAVLink_mission_request_int_message,
                mavlink2.MAVLink_mission_request_message,
            ),
        ):
            if (
                msg.target_system != link.sysid
                or msg.mission_type != MISSION
                or not 0 <= msg.seq < len(link.items)
            ):
                return
            item = copy.copy(link.items[msg.seq])
            if isinstance(msg, mavlink2.MAVLink_mission_request_int_message):
                reply = mission_item_to_int(item)
            else:
                reply = item
            reply.target_system, reply.target_component = src, srccomp
            reply.mission_type = MISSION
        else:
            return  # never forwarded: SITL must not see QGC
        self._send(link, bytes(reply.pack(mav)))
        self.stats.answered += 1

    @staticmethod
    def _param_index(link: RelayLink, index: int, name: str) -> int | None:
        """Resolve PARAM_REQUEST_READ's index (or name, when index is -1)."""
        if 0 <= index < len(link.params):
            return index
        return link.param_index.get(name)

    def _send(self, link: RelayLink, packet: bytes) -> None:
        try:
            link.udp.sendto(packet, self.qgc_addr)
        except OSError:
            pass  # QGC not up yet (or gone): telemetry is best effort

"""Tests for the read-only QGC relay: SITL -> QGC only, missions from the plan."""

from __future__ import annotations

import socket
import time
import unittest
from typing import TypeVar

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from simulator.visualizer.QGroundControl.param_snapshot import ParamValue
from simulator.visualizer.QGroundControl.relay import ViewerRelay

SYSID = 3
PARAMS = [ParamValue(f"P{i}", float(i), 9) for i in range(100)]

M = TypeVar("M", bound=mavlink2.MAVLink_message)
Count = mavlink2.MAVLink_mission_count_message
ItemInt = mavlink2.MAVLink_mission_item_int_message
ParamMsg = mavlink2.MAVLink_param_value_message


def _item(seq: int) -> mavlink2.MAVLink_mission_item_message:
    return mavlink2.MAVLink_mission_item_message(
        SYSID, 1, seq, mavlink2.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        mavlink2.MAV_CMD_NAV_WAYPOINT, 0, 1, 0, 0, 0, 0,
        -35.0 + seq * 1e-4, 149.0, 10.0,
    )  # fmt: skip


def _recv(
    sock: socket.socket, parser: mavlink2.MAVLink, want: type[M], timeout: float = 3.0
) -> M:
    """Read `sock` until a `want` message arrives; return the latest one."""
    got: list[mavlink2.MAVLink_message] = []
    deadline = time.monotonic() + timeout
    sock.settimeout(0.1)
    while time.monotonic() < deadline:
        try:
            data = sock.recv(65536)
        except TimeoutError:
            continue
        got.extend(m for m in parser.parse_buffer(data) or [])
        matches = [m for m in got if isinstance(m, want)]
        if matches:
            return matches[-1]
    raise AssertionError(f"no {want.__name__} within {timeout}s; got {got}")


class ViewerRelayTest(unittest.TestCase):
    """A fake SITL (TCP listener) and a fake QGC (UDP port) around the relay."""

    def setUp(self) -> None:
        """Start a fake SITL, a fake QGC and the relay between them."""
        self.sitl_srv = socket.create_server(("127.0.0.1", 0))
        self.qgc = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.qgc.bind(("127.0.0.1", 0))
        self.items = [_item(i) for i in range(3)]
        self.relay = ViewerRelay(
            {SYSID: (self.sitl_srv.getsockname()[1], self.items, PARAMS)},
            self.qgc.getsockname(),
        )
        self.relay.start()
        self.sitl_srv.settimeout(3.0)
        self.sitl, _ = self.sitl_srv.accept()
        self.vehicle = mavlink2.MAVLink(None, srcSystem=SYSID, srcComponent=1)
        self.gcs = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)

    def tearDown(self) -> None:
        """Stop the relay and close the fakes."""
        self.relay.stop()
        for sock in (self.sitl, self.sitl_srv, self.qgc):
            sock.close()

    def _sitl_heartbeat(self) -> tuple[str, int]:
        """Send a HEARTBEAT split in two TCP writes; return the relay's address."""
        hb = self.vehicle.heartbeat_encode(2, 3, 0, 0, 0).pack(self.vehicle)
        self.sitl.sendall(hb[:5])
        time.sleep(0.05)
        self.sitl.sendall(hb[5:])
        self.qgc.settimeout(3.0)
        data, addr = self.qgc.recvfrom(65536)
        self.assertEqual(data, hb)  # whole packet, one datagram, unchanged
        return addr

    def test_forwards_whole_packets_and_never_writes_to_sitl(self) -> None:
        """SITL's stream reaches QGC; QGC's traffic never reaches SITL."""
        relay_addr = self._sitl_heartbeat()
        for msg in (
            self.gcs.heartbeat_encode(6, 8, 0, 0, 0),
            self.gcs.param_request_list_encode(SYSID, 1),
            self.gcs.command_long_encode(SYSID, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0),
            self.gcs.set_mode_encode(SYSID, 1, 4),
        ):
            self.qgc.sendto(msg.pack(self.gcs), relay_addr)
        time.sleep(0.5)
        self.sitl.settimeout(0.3)
        with self.assertRaises(TimeoutError):
            self.sitl.recv(1)  # nothing, ever
        self.assertEqual(self.relay.stats.from_qgc, 4)
        self.assertEqual(self.relay.stats.answered, 1)  # the parameter list

    def test_serves_the_mission_from_the_plan(self) -> None:
        """MISSION_REQUEST_LIST/_INT are answered by the relay, as the vehicle."""
        relay_addr = self._sitl_heartbeat()
        reader = mavlink2.MAVLink(None)
        req = self.gcs.mission_request_list_encode(SYSID, 1, 0)
        self.qgc.sendto(req.pack(self.gcs), relay_addr)
        count = _recv(self.qgc, reader, Count)
        self.assertEqual((count.count, count.get_srcSystem()), (3, SYSID))
        for seq in range(3):
            req = self.gcs.mission_request_int_encode(SYSID, 1, seq, 0)
            self.qgc.sendto(req.pack(self.gcs), relay_addr)
            item = _recv(self.qgc, reader, ItemInt)
            self.assertEqual((item.seq, item.target_system), (seq, 255))
            self.assertEqual(item.x, int(self.items[seq].x * 1e7))
        fence = self.gcs.mission_request_list_encode(SYSID, 1, 1)
        self.qgc.sendto(fence.pack(self.gcs), relay_addr)
        self.assertEqual(_recv(self.qgc, reader, Count).count, 0)
        self.sitl.settimeout(0.3)
        with self.assertRaises(TimeoutError):
            self.sitl.recv(1)

    def test_serves_the_parameter_snapshot(self) -> None:
        """The whole list, paced, then single reads by index and by name."""
        relay_addr = self._sitl_heartbeat()
        reader = mavlink2.MAVLink(None)
        req = self.gcs.param_request_list_encode(SYSID, 1)
        self.qgc.sendto(req.pack(self.gcs), relay_addr)
        got: dict[int, tuple[str, float]] = {}
        deadline = time.monotonic() + 3.0
        self.qgc.settimeout(0.1)
        while len(got) < len(PARAMS) and time.monotonic() < deadline:
            try:
                data = self.qgc.recv(65536)
            except TimeoutError:
                continue
            for m in reader.parse_buffer(data) or []:
                if isinstance(m, ParamMsg):
                    self.assertEqual(m.param_count, len(PARAMS))
                    got[m.param_index] = (m.param_id, m.param_value)
        self.assertEqual(got, {i: (p.name, p.value) for i, p in enumerate(PARAMS)})
        for index, name in ((7, b""), (-1, b"P42")):
            read = self.gcs.param_request_read_encode(SYSID, 1, name, index)
            self.qgc.sendto(read.pack(self.gcs), relay_addr)
            m = _recv(self.qgc, reader, ParamMsg)
            self.assertEqual(m.param_id, "P7" if index == 7 else "P42")
        self.sitl.settimeout(0.3)
        with self.assertRaises(TimeoutError):
            self.sitl.recv(1)

    def test_announced_parameter_changes_update_the_copy(self) -> None:
        """A value ArduPilot announces reaches QGC and later re-reads."""
        relay_addr = self._sitl_heartbeat()
        reader = mavlink2.MAVLink(None)
        change = self.vehicle.param_value_encode(
            b"P7", 99.0, 9, len(PARAMS), 65535
        )  # ArduPilot: -1
        self.sitl.sendall(change.pack(self.vehicle))
        seen = _recv(self.qgc, reader, ParamMsg)
        self.assertEqual((seen.param_id, seen.param_value), ("P7", 99.0))
        for index, name in ((7, b""), (-1, b"P7")):
            read = self.gcs.param_request_read_encode(SYSID, 1, name, index)
            self.qgc.sendto(read.pack(self.gcs), relay_addr)
            m = _recv(self.qgc, reader, ParamMsg)
            self.assertEqual(
                (m.param_id, m.param_value, m.param_index), ("P7", 99.0, 7)
            )
        self.assertEqual(PARAMS[7].value, 7.0)  # the caller's list is untouched


if __name__ == "__main__":
    unittest.main()

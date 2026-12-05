"""Tests for the shared MAVLink message builders."""

from __future__ import annotations

import unittest
from typing import cast

from fake_link import ORIGIN, FakeConn, bind
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.entities.riddata import RIDData
from simulator.helpers.connections.mavlink.enums import CmdSet, Frame
from simulator.helpers.connections.mavlink.streams import (
    POSITION_TYPE_MASK,
    POSITION_VELOCITY_TYPE_MASK,
    ask_msg,
    encode_position_target,
    stop_msg,
)
from simulator.helpers.connections.zeromq import wait_for_ack
from simulator.helpers.coordinates import ENU, GRA
from simulator.planner.actions.navigation import GoTo
from simulator.runtime.mitm.strategies import HijackPursuitStrategy


def decode(msg: mavlink.MAVLink_message) -> mavlink.MAVLink_message:
    """Pack and decode, as the receiver sees it."""
    raw = msg.pack(mavlink.MAVLink(None, srcSystem=255, srcComponent=190))
    return mavlink.MAVLink(None).decode(bytearray(raw))


class StreamRequestTests(unittest.TestCase):
    """MESSAGE_INTERVAL requests built by `ask_msg` / `stop_msg`."""

    def test_stop_is_interval_minus_one(self) -> None:
        """Stop is interval minus one."""
        conn = FakeConn()
        stop = cast(
            "mavlink.MAVLink_command_long_message",
            decode(stop_msg(conn, 33)),  # type: ignore[arg-type]
        )
        self.assertEqual(stop.command, CmdSet.MESSAGE_INTERVAL)
        self.assertEqual((stop.param1, stop.param2), (33, -1))
        ask = decode(ask_msg(conn, 33, interval=12345))  # type: ignore[arg-type]
        self.assertEqual(
            cast("mavlink.MAVLink_command_long_message", ask).param2, 12345
        )


class PositionTargetTests(unittest.TestCase):
    """SET_POSITION_TARGET_GLOBAL_INT built by `encode_position_target`."""

    TARGET = GRA(-35.1234567, 149.7654321, 12.5)

    def encode(
        self, velocity: ENU | None
    ) -> mavlink.MAVLink_set_position_target_global_int_message:
        """Encode a target at `TARGET` for vehicle 7 and decode it."""
        msg = encode_position_target(mavlink.MAVLink(None), 7, 1, self.TARGET, velocity)
        return cast(
            "mavlink.MAVLink_set_position_target_global_int_message", decode(msg)
        )

    def test_position_only(self) -> None:
        """Position only."""
        m = self.encode(None)
        lat, lon, alt = self.TARGET.to_global_int_alt_in_meters()
        self.assertEqual((m.target_system, m.target_component), (7, 1))
        self.assertEqual(m.coordinate_frame, Frame.GLOBAL_INT)
        self.assertEqual(m.type_mask, POSITION_TYPE_MASK)
        self.assertEqual((m.lat_int, m.lon_int), (lat, lon))
        self.assertAlmostEqual(m.alt, alt, places=5)
        self.assertEqual((m.vx, m.vy, m.vz), (0.0, 0.0, 0.0))

    def test_velocity_feed_forward_is_ned(self) -> None:
        """Velocity feed forward is ned."""
        m = self.encode(ENU(1.5, -2.0, 0.5))  # east, north, up
        self.assertEqual(m.type_mask, POSITION_VELOCITY_TYPE_MASK)
        self.assertEqual((m.vx, m.vy, m.vz), (-2.0, 1.5, -0.5))  # north, east, down

    def test_step_sends_target_for_its_vehicle(self) -> None:
        """Step sends target for its vehicle."""
        step = GoTo(wp=ENU(3, 4, 5), name="x")
        link = bind(step)
        step.send_position_target(ENU(3, 4, 5))
        (sent,) = link.sent()
        m = cast("mavlink.MAVLink_set_position_target_global_int_message", sent)
        lat, lon, _ = ORIGIN.to_abs(ENU(3, 4, 5)).to_global_int_alt_in_meters()
        self.assertEqual((m.target_system, m.lat_int, m.lon_int), (1, lat, lon))

    def test_hijack_pursuit_targets_victim_autopilot(self) -> None:
        """Hijack pursuit targets victim autopilot."""
        injected: list[mavlink.MAVLink_message] = []

        class _Ctx:
            sysid = 3

            def inject_to_logic(self, msg: mavlink.MAVLink_message) -> None:
                injected.append(decode(msg))

        strategy = HijackPursuitStrategy(target_sysid=2)
        strategy.ctx = _Ctx()  # type: ignore[assignment]
        rid = RIDData(2, self.TARGET, ENU(0, 0, 0), ENU(0, 0, 0), 0, 0, 0, 0, 0, 0)
        strategy._inject_target(rid)  # pyright: ignore[reportPrivateUsage]
        m = cast("mavlink.MAVLink_set_position_target_global_int_message", injected[0])
        self.assertEqual((m.target_system, m.target_component), (3, 1))
        self.assertEqual(m.type_mask, POSITION_TYPE_MASK)


class WaitForAckTests(unittest.TestCase):
    """The DONE/ACK handshake helper."""

    def test_skips_timeouts_and_unexpected_replies(self) -> None:
        """Skips timeouts and unexpected replies."""
        import zmq

        replies: list[str | type[zmq.Again]] = [zmq.Again, "HELLO", zmq.Again, "ACK"]

        class _Sock:
            def recv_string(self) -> str:
                reply = replies.pop(0)
                if isinstance(reply, str):
                    return reply
                raise reply()

        with self.assertLogs(level="WARNING") as logs:
            wait_for_ack(_Sock(), "GCS test")  # type: ignore[arg-type]
        self.assertEqual(replies, [])
        self.assertIn("GCS test ignoring unexpected message: HELLO", logs.output[0])


if __name__ == "__main__":
    unittest.main()

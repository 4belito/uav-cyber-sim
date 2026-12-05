"""Tests for waypoint plans and their navigation/landing steps."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

from fake_link import ORIGIN, FakeManager, bind
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.helpers.connections.mavlink.enums import Cmd, LandState, MsgID
from simulator.helpers.coordinates import ENU, ENUPose, GRAPose
from simulator.helpers.math import enu_bearing
from simulator.planner.action import LATE_TOLERANCE_S, Action
from simulator.planner.actions.land import Land, PlaneLand
from simulator.planner.actions.navigation import GoTo, PlaneGoTo, make_path
from simulator.planner.plans.auto import AutoPlan
from simulator.planner.plans.guided_waypoint import GuidedWaypointPlan
from simulator.planner.plans.intervention import InterventionPlan
from simulator.planner.plans.pursuit import PursuitPlan
from simulator.planner.plans.trajectory import TrajectoryPlan
from simulator.planner.step import State, Step
from simulator.planner.trajectories import LinearTrajectory

if TYPE_CHECKING:
    from simulator.config import Firmware
    from simulator.planner.plan import Plan
    from simulator.runtime.vehicle.mav_manager import MAVLinkManager

FIRMWARES: tuple[Firmware, ...] = ("ArduCopter", "ArduPlane")
WPS = [ENU(0, 0, 0), ENU(0, 50, 10), ENU(40, 50, 12), ENU(40, 0, 10), ENU(0, 0, 0)]


def outline(plan: Plan) -> list[tuple[str, list[str]]]:
    """Return (action name, step class names) for every action of a plan."""
    return [
        (str(action.name), [type(step).__name__ for step in action.steps])
        for action in plan.steps
    ]


def last_step(plan: Plan) -> Any:
    """Return the final step of the final action."""
    return plan.steps[-1].steps[-1]


def roundtrip(plan: Plan) -> Plan:
    """Rebuild a plan from its spec, serialized as the process config does."""
    kwargs: dict[str, Any] = json.loads(json.dumps(plan.get_spec().kwargs))
    return type(plan).from_spec(**kwargs)


class SpecRoundTripTests(unittest.TestCase):
    """`from_spec(**get_spec().kwargs)` must rebuild the same plan."""

    def assert_roundtrip(self, plan: Plan) -> None:
        """Assert the rebuilt plan has the same spec and step outline."""
        rebuilt = roundtrip(plan)
        self.assertEqual(rebuilt.get_spec(), plan.get_spec())
        self.assertEqual(outline(rebuilt), outline(plan))

    def test_guided(self) -> None:
        """Guided."""
        for fw in FIRMWARES:
            for land in (True, False):
                for start in (None, 12.5):
                    with self.subTest(fw=fw, land=land, start=start):
                        self.assert_roundtrip(
                            GuidedWaypointPlan(
                                name="g",
                                wps=WPS,
                                firmware=fw,
                                land=land,
                                fly_not_before_s=start,
                                wp_margin=3.0,
                            )
                        )

    def test_intervention(self) -> None:
        """Intervention."""
        for fw in FIRMWARES:
            for land, resume in ((True, False), (False, True), (False, False)):
                with self.subTest(fw=fw, land=land, resume=resume):
                    self.assert_roundtrip(
                        InterventionPlan(
                            name="i",
                            wps=WPS[1:3],
                            firmware=fw,
                            land=land,
                            resume=resume,
                            autoland_alt=7.0,
                        )
                    )

    def test_auto(self) -> None:
        """Auto."""
        with tempfile.TemporaryDirectory() as tmp:
            plan = AutoPlan.square_traj(
                side_len=20,
                alt=10,
                gra_origin=GRAPose(-35.36, 149.16, 0, 0),
                relative_home=ENUPose(0, 0, 0, 0),
                firmware="ArduCopter",
                mission_path=str(Path(tmp) / "m.waypoints"),
            )
            self.assert_roundtrip(plan)

    def test_missing_fields_raise(self) -> None:
        """Missing fields raise."""
        with self.assertRaises(ValueError):
            GuidedWaypointPlan.from_spec(name="g", wps=[])
        with self.assertRaises(ValueError):
            InterventionPlan.from_spec(name="i", firmware="ArduCopter")
        with self.assertRaises(ValueError):
            AutoPlan.from_spec(name="a", firmware="ArduCopter")


class _Mark(Step):
    """Step that records whether it was started."""

    def __init__(self) -> None:
        super().__init__(name="mark")
        self.started = False

    def exec_fn(self) -> None:
        self.started = True

    def check_fn(self) -> bool:
        return True


def bound_action(not_before_s: float | None) -> tuple[Action[Step], _Mark, Any]:
    """Return an action holding one `_Mark` step, bound to a fake link."""
    manager = FakeManager()
    action = Action[Step](name="FLY", not_before_s=not_before_s)
    mark = _Mark()
    action.add(mark)
    action.bind(ORIGIN, cast("MAVLinkManager", manager))
    return action, mark, manager


class NotBeforeGateTests(unittest.TestCase):
    """`Action.not_before_s` holds the action until a launch-relative sim time."""

    def test_waits_then_starts(self) -> None:
        """No step runs before the time; the position stream is asked once."""
        action, mark, link = bound_action(30.0)
        for elapsed in (None, 29.0, 29.9):
            link.state.elapsed_s = elapsed
            action.act()
            self.assertEqual(action.state, State.NOT_STARTED)
        sent = link.sent()
        self.assertEqual(len(sent), 1)
        ask = cast("mavlink.MAVLink_command_long_message", sent[0])
        self.assertEqual(ask.param1, MsgID.GLOBAL_POSITION_INT)
        link.state.elapsed_s = 30.0
        action.act()  # starts
        action.act()  # runs the step
        self.assertTrue(mark.started)

    def test_late_gate_warns_and_starts(self) -> None:
        """Reaching the gate well past its time starts at once, with a warning."""
        action, mark, link = bound_action(30.0)
        link.state.elapsed_s = 42.0
        with self.assertLogs(level="WARNING") as logs:
            action.act()
        self.assertIn("12.0 s late", logs.output[0])
        action.act()
        self.assertTrue(mark.started)

    def test_on_time_gate_does_not_warn(self) -> None:
        """Waiting at the gate, or reaching it within the tolerance, is quiet."""
        for elapsed in (10.0, 30.0 + LATE_TOLERANCE_S):
            with self.subTest(elapsed=elapsed):
                action, _, link = bound_action(30.0)
                link.state.elapsed_s = elapsed
                with self.assertNoLogs(level="WARNING"):
                    action.act()

    def test_none_does_not_gate(self) -> None:
        """Without a time the action starts at once and sends nothing."""
        action, mark, link = bound_action(None)
        action.act()
        action.act()
        self.assertTrue(mark.started)
        self.assertEqual(link.sent(), [])


class PlanNotBeforeTests(unittest.TestCase):
    """`plan_not_before_s` holds the whole plan; FLY has its own time."""

    def plans(self, not_before_s: float | None, tmp: str) -> list[Plan]:
        """One plan of each kind that accepts `plan_not_before_s`."""
        return [
            GuidedWaypointPlan(
                name="g", wps=WPS, firmware="ArduCopter", plan_not_before_s=not_before_s
            ),
            AutoPlan.square_traj(
                side_len=20,
                alt=10,
                gra_origin=GRAPose(-35.36, 149.16, 0, 0),
                relative_home=ENUPose(0, 0, 0, 0),
                firmware="ArduCopter",
                mission_path=str(Path(tmp) / "m.waypoints"),
                plan_not_before_s=not_before_s,
            ),
            PursuitPlan(
                name="p",
                target_sysid=2,
                firmware="ArduCopter",
                plan_not_before_s=not_before_s,
            ),
            trajectory_plan(not_before_s=not_before_s),
        ]

    def test_plan_time_is_a_field_not_a_step(self) -> None:
        """Same actions with or without it; kept by the spec round-trip."""
        with tempfile.TemporaryDirectory() as tmp:
            for plain, timed in zip(
                self.plans(None, tmp), self.plans(30.0, tmp), strict=True
            ):
                with self.subTest(plan=type(timed).__name__):
                    self.assertIsNone(plain.not_before_s)
                    self.assertEqual(timed.not_before_s, 30.0)
                    self.assertEqual(outline(timed), outline(plain))
                    rebuilt = roundtrip(timed)
                    self.assertEqual(rebuilt.get_spec(), timed.get_spec())
                    self.assertEqual(rebuilt.not_before_s, 30.0)

    def test_fly_time_gates_the_main_fly_after_the_first_point(self) -> None:
        """The last FLY waits; the FLY before it goes to the first point."""
        guided = GuidedWaypointPlan(
            name="g", wps=WPS, firmware="ArduCopter", fly_not_before_s=80.0
        )
        traj = trajectory_plan()
        for plan, first in ((guided, WPS[1]), (traj, ENU(0, 0, 10))):
            with self.subTest(plan=type(plan).__name__):
                flies = [a for a in plan.steps if a.name == Action.Names.FLY]
                self.assertEqual(flies[-1].not_before_s, 80.0)
                self.assertIsNone(flies[-2].not_before_s)
                self.assertEqual([cast("GoTo", s).wp for s in flies[-2].steps], [first])


def trajectory_plan(not_before_s: float | None = None) -> TrajectoryPlan:
    """Return a straight-line trajectory plan that sets off at t=80 s."""
    return TrajectoryPlan(
        name="t",
        trajectory=LinearTrajectory(ENU(0, 0, 10), ENU(1, 0, 0)),
        firmware="ArduCopter",
        fly_not_before_s=80.0,
        duration_s=30.0,
        plan_not_before_s=not_before_s,
    )


class LandingTailTests(unittest.TestCase):
    """Both waypoint plans end with the same firmware-specific landing."""

    def test_guided_plane_lands_below_last_wp_on_final_leg_bearing(self) -> None:
        """Guided plane lands below last wp on final leg bearing."""
        plan = GuidedWaypointPlan(name="g", wps=WPS, firmware="ArduPlane")
        step = last_step(plan)
        self.assertIsInstance(step, PlaneLand)
        bearing = enu_bearing(WPS[-2], WPS[-1]) or 0.0
        self.assertEqual(step.land_wp, ENUPose(WPS[-1].x, WPS[-1].y, 0, bearing))

    def test_intervention_plane_uses_given_bearing(self) -> None:
        """Intervention plane uses given bearing."""
        plan = InterventionPlan(
            name="i", wps=WPS[1:3], firmware="ArduPlane", land=True, land_bearing=33.0
        )
        step = last_step(plan)
        self.assertIsInstance(step, PlaneLand)
        self.assertEqual(step.land_wp, ENUPose(WPS[2].x, WPS[2].y, 0, 33.0))

    def test_copter_lands_in_place(self) -> None:
        """Copter lands in place."""
        for plan in (
            GuidedWaypointPlan(name="g", wps=WPS, firmware="ArduCopter"),
            InterventionPlan(name="i", wps=WPS[1:3], firmware="ArduCopter", land=True),
        ):
            with self.subTest(plan=type(plan).__name__):
                self.assertIs(type(last_step(plan)), Land)

    def test_no_land_holds(self) -> None:
        """No land holds."""
        plan = GuidedWaypointPlan(name="g", wps=WPS, firmware="ArduCopter", land=False)
        self.assertEqual(type(last_step(plan)).__name__, "HoldStep")


class RelativePathTests(unittest.TestCase):
    """Plans built from paths relative to an ENU origin."""

    def test_square_is_rectangle_with_equal_sides(self) -> None:
        """Square is rectangle with equal sides."""
        for fw in FIRMWARES:
            with self.subTest(fw=fw):
                sq = GuidedWaypointPlan.square_traj(side_len=25, alt=10, firmware=fw)
                rect = GuidedWaypointPlan.rectangle_traj(
                    xlen=25, ylen=25, alt=10, firmware=fw, name="guided_square_plan"
                )
                self.assertEqual(sq.get_spec(), rect.get_spec())

    def test_default_origin_and_home_are_zero(self) -> None:
        """Default origin and home are zero."""
        rel = [ENU(0, 0, 0), ENU(10, 0, 5), ENU(0, 0, 0)]
        zero = ENUPose(0, 0, 0, 0)
        implicit = GuidedWaypointPlan.from_relative_path(
            relative_path=rel, firmware="ArduCopter"
        )
        explicit = GuidedWaypointPlan.from_relative_path(
            relative_path=rel,
            firmware="ArduCopter",
            enu_origin=zero,
            relative_home=zero,
        )
        self.assertEqual(implicit.get_spec(), explicit.get_spec())


class GoToTests(unittest.TestCase):
    """Copter and plane waypoint steps."""

    def test_default_margins(self) -> None:
        """Default margins."""
        self.assertEqual(GoTo(wp=ENU(1, 2, 3), name="c").wp_margin, 0.5)
        self.assertEqual(PlaneGoTo(wp=ENU(1, 2, 3), name="p").wp_margin, 70.0)
        self.assertEqual(
            PlaneGoTo(wp=ENU(1, 2, 3), name="p", wp_margin=25).wp_margin, 25
        )

    def test_make_path_picks_step_by_firmware(self) -> None:
        """Make path picks step by firmware."""
        for fw, cls in (("ArduCopter", GoTo), ("ArduPlane", PlaneGoTo)):
            action = make_path(wps=WPS[1:3], firmware=cast("Firmware", fw))
            self.assertEqual([type(s) for s in action.steps], [cls, cls])

    def test_exec_sends_target_then_position_stream_request(self) -> None:
        """Exec sends target then position stream request."""
        cases: tuple[tuple[GoTo, str], ...] = (
            (GoTo(wp=ENU(3, 4, 5), name="c"), "SET_POSITION_TARGET_GLOBAL_INT"),
            (PlaneGoTo(wp=ENU(3, 4, 5), name="p"), "COMMAND_INT"),
        )
        for step, target_type in cases:
            with self.subTest(step=type(step).__name__):
                link = bind(step)
                step.exec_fn()
                sent = link.sent()
                self.assertEqual([m.get_type() for m in sent][0], target_type)
                if target_type == "COMMAND_INT":
                    cmd = cast("mavlink.MAVLink_command_int_message", sent[0])
                    self.assertEqual(cmd.command, Cmd.DO_REPOSITION)
                ask = cast("mavlink.MAVLink_command_long_message", sent[1])
                self.assertEqual(ask.param1, MsgID.GLOBAL_POSITION_INT)

    def test_arrival_stops_position_stream(self) -> None:
        """Arrival stops position stream."""
        for step in (
            GoTo(wp=ENU(3, 4, 5), name="c"),
            PlaneGoTo(wp=ENU(3, 4, 5), name="p"),
        ):
            with self.subTest(step=type(step).__name__):
                link = bind(step)
                gra = step.origin.to_abs(step.wp)
                lat, lon, alt = gra.to_global_int()
                link.state.msgs["GLOBAL_POSITION_INT"] = (
                    mavlink.MAVLink_global_position_int_message(
                        0, lat, lon, alt, 0, 0, 0, 0, 0
                    )
                )
                self.assertTrue(step.check_fn())
                stop = cast("mavlink.MAVLink_command_long_message", link.sent()[-1])
                self.assertEqual(stop.param1, MsgID.GLOBAL_POSITION_INT)
                self.assertEqual(stop.param2, -1)


class LandStreamTests(unittest.TestCase):
    """Copter touchdown must leave the GLOBAL_POSITION_INT stream on."""

    def test_copter_land_keeps_global_position_stream(self) -> None:
        """
        Copter land keeps global position stream.

        Remote ID, GCS position recording and RID localization read that
        stream after the vehicle lands (Logic requests it at the RID rate).
        """
        step = Land(name="l", msg_land_interval=100_000, msg_pos_interval=100_000)
        link = bind(step)
        step.exec_fn()
        link.conn.sink.data.clear()
        link.state.msgs["EXTENDED_SYS_STATE"] = (
            mavlink.MAVLink_extended_sys_state_message(0, LandState.ON_GROUND)
        )
        self.assertTrue(step.check_fn())
        stopped = [
            cast("mavlink.MAVLink_command_long_message", m).param1 for m in link.sent()
        ]
        self.assertNotIn(MsgID.GLOBAL_POSITION_INT, stopped)


if __name__ == "__main__":
    unittest.main()

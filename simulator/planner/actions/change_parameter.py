"""
Firmware-aware parameter changes via MAVLink SET_PARAM.

Navigation speed:
ArduCopter: WPNAV_SPEED (cm/s) — controls waypoint navigation speed.
ArduPlane:  AIRSPEED_CRUISE (m/s) — TECS cruise airspeed target.
            Requires ARSPD_USE=1 (airspeed sensor enabled) to take effect;
            without it TECS ignores this value and uses TRIM_THROTTLE instead.

Waypoint radius (when an AUTO mission counts a waypoint as reached):
ArduCopter: WPNAV_RADIUS (cm).
ArduPlane:  WP_RADIUS (m, an integer parameter).
"""

from __future__ import annotations

from typing import Literal

from simulator.helpers.ardupilot.enums import AirSpeed, WPNav
from simulator.helpers.connections.mavlink.enums import ParamType
from simulator.planner.action import Action
from simulator.planner.step import Step

# ArduPlane's waypoint acceptance radius (not in the generated enums).
PLANE_WP_RADIUS = b"WP_RADIUS"


class SetParam(Step):
    """Set one parameter and wait until the vehicle echoes the new value."""

    def __init__(self, name: str, param_id: bytes, param_value: float) -> None:
        super().__init__(name)
        self.param_id = param_id
        self.param_value = param_value
        self.expected_id = self.param_id.decode("ascii")

    def exec_fn(self) -> None:
        """Send PARAM_SET for this parameter."""
        # Drain stale PARAM_VALUE so check_fn only sees replies to this PARAM_SET.
        while self.mav_manager.state.wait_for("PARAM_VALUE", timeout=0) is not None:
            pass

        msg = self.conn.mav.param_set_encode(
            self.conn.target_system,
            self.conn.target_component,
            self.param_id,
            self.param_value,
            ParamType.REAL32,
        )
        self.mav_manager.send(msg)

    def check_fn(self) -> bool:
        """Return True once the autopilot echoes the new value."""
        # Scan queued PARAM_VALUE for ours; discard the rest.
        wait = self.mav_manager.state.wait_for
        while (msg := wait("PARAM_VALUE", timeout=0)) is not None:
            if isinstance(msg.param_id, (bytes, bytearray)):
                param_id = msg.param_id.decode("ascii", errors="replace")
            param_id = msg.param_id.rstrip("\x00")
            value_ok = abs(msg.param_value - self.param_value) < 0.01
            if param_id == self.expected_id and value_ok:
                return True
        return False


class SetSpeed(SetParam):
    """Set the vehicle's navigation speed parameter."""

    def __init__(
        self,
        name: str,
        speed: float,
        firmware: Literal["ArduPlane", "ArduCopter"],
    ) -> None:
        match firmware:
            case "ArduPlane":
                param_id, value = AirSpeed.CRUISE.value, speed  # m/s
            case "ArduCopter":
                param_id, value = WPNav.SPEED.value, speed * 100  # cm/s
        super().__init__(name, param_id, value)


class SetWaypointRadius(SetParam):
    """Set the radius within which an AUTO mission counts a waypoint reached."""

    def __init__(
        self,
        name: str,
        radius: float,
        firmware: Literal["ArduPlane", "ArduCopter"],
    ) -> None:
        match firmware:
            case "ArduPlane":
                param_id, value = PLANE_WP_RADIUS, float(round(radius))  # m, int
            case "ArduCopter":
                param_id, value = WPNav.RADIUS.value, radius * 100  # cm
        super().__init__(name, param_id, value)


def make_change_nav_speed(
    speed: float,
    firmware: Literal["ArduPlane", "ArduCopter"] = "ArduCopter",
) -> "Action[Step]":
    """Return an Action that sets the vehicle's navigation speed."""
    name = Action.Names.CHANGE_NAVSPEED
    action: Action[Step] = Action[Step](name=name, emoji=name.emoji)
    action.add(
        SetSpeed(name=f"Set speed to {speed:.2f} m/s", speed=speed, firmware=firmware)
    )
    return action


def make_change_wp_radius(
    radius: float,
    firmware: Literal["ArduPlane", "ArduCopter"] = "ArduCopter",
) -> "Action[Step]":
    """Return an Action that sets the AUTO waypoint acceptance radius."""
    name = Action.Names.CHANGE_WP_RADIUS
    action: Action[Step] = Action[Step](name=name, emoji=name.emoji)
    action.add(
        SetWaypointRadius(
            name=f"Set waypoint radius to {radius:.1f} m",
            radius=radius,
            firmware=firmware,
        )
    )
    return action

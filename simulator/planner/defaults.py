"""
What plan arguments left as `None` resolve to, per firmware.

The same rule holds in AUTO (`AutoPlan`) and GUIDED (`GuidedWaypointPlan`,
`InterventionPlan`):

- `wp_margin` → `WP_MARGIN[firmware]` (m), the radius at which a waypoint
  counts as reached. In GUIDED, Logic sends the next waypoint then; in AUTO it
  is written to the firmware (`WPNAV_RADIUS`, `WP_RADIUS`). For the plane it
  must exceed `WP_LOITER_RAD` (20 m in `gazebo-zephyr.parm`), or in GUIDED the
  plane circles the waypoint without reaching it.
- `navigation_speed` → left unchanged: the vehicle flies at its parameter-file
  speed (copter `WPNAV_SPEED`, 10 m/s; plane `AIRSPEED_CRUISE`, 11 m/s).
- `takeoff_alt` → the first navigation waypoint's altitude.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from simulator.config import Firmware

WP_MARGIN: dict[Firmware, float] = {
    "ArduCopter": 2.0,  # ArduCopter's own WPNAV_RADIUS default
    "ArduPlane": 30.0,  # above the Zephyr's WP_LOITER_RAD of 20 m
}

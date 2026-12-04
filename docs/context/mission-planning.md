# Mission Planning: AutoPlan, Upload, and QGC Display

## AutoPlan Execution Order

File: `simulator/planner/plans/auto.py`

The current action order is:

```
make_upload_mission ← uploads the mission to ArduPilot (first action)
Plan.arm()          ← pre_arm + set GUIDED mode + arm (takes 10-30 s)
make_start_mission  ← switches to AUTO mode
make_monitoring     ← waits for mission completion
```

QGC downloads the mission only once, right after it connects, and this upload
finishes ~0.7 s after Logic's first heartbeat, so a QGC already running reads
`count: 0` and never shows the waypoints. The QGC visualizer therefore starts QGC
only after every `AutoPlan` mission is on board (see `mavlink-routing.md`,
"QGC Downloads the Mission Only Once").

> **Confidence:** Confirmed from repo (`simulator/planner/plans/auto.py`)

## Mission Upload Protocol (`simulator/planner/actions/upload_mission.py`)

### Key Design Decisions

**`from_scratch=True` (default)**: a `ClearMission` step (`MISSION_CLEAR_ALL`)
runs before the upload. `MISSION_CLEAR_ALL` makes ArduPilot broadcast
`MISSION_CURRENT(total=0)` on every link.

**`SendMissionCount` resends**: for the first ~1–3 s after boot ArduPilot rejects
`MISSION_COUNT` ("Only 0 items are supported", `MISSION_ACK` NO_SPACE) until its
mission storage is ready. `check_fn` is non-blocking and resends `MISSION_COUNT`
at most every `RESEND_INTERVAL_S = 0.2` s until `MISSION_REQUEST(seq=0)` arrives;
a typical upload sends 3–8 counts. (A blocking retry loop with no delay once sent
thousands per vehicle and froze Logic's main loop.)

**No file cache**: each `SendMissionItem` re-reads the mission file
(`MissionLoader().load`).

### Step Sequence in `make_upload_mission()`

```
ClearMission        ← (if from_scratch) MISSION_CLEAR_ALL; waits for MISSION_ACK
SendMissionCount    ← sends MISSION_COUNT(N); waits for MISSION_REQUEST(seq=0)
SendMissionItem[0]  ← sends item 0; waits for MISSION_REQUEST(seq=1)
SendMissionItem[1]  ← ...
...
SendMissionItem[N-1]← last item; waits for MISSION_ACK(ACCEPTED)
```

There is no `PushMissionToGCS` step (Logic does not touch the QGC link); the QGC
display is handled by when QGC is launched.

> **Confidence:** Confirmed from repo (`simulator/planner/actions/upload_mission.py`)

## `Plan.arm()` Composition

File: `simulator/planner/plan.py`

```python
Plan.arm() returns:
  make_pre_arm(firmware=...)   # waits for EKF health (10-30 s)
  make_set_mode(GUIDED)        # switches to GUIDED mode
  [make_change_nav_speed(...)] # optional, if speed != 5.0
  make_arm()                   # arms the vehicle
```

> **Confidence:** Confirmed from repo (`simulator/planner/plan.py:118-141`)

## GuidedWaypointPlan: ArduPlane Implementation

File: `simulator/planner/plans/guided_waypoint.py`

### Takeoff — `PlaneTakeOff` (`takeoff.py`)

```
exec_fn():
  PARAM_SET AUTOLAND_DIR_OFF = (approach_heading - home_heading) % 360  ← must be before mode switch
  PARAM_SET TKOFF_ALT = altitude
  set_mode(PlaneMode.TAKEOFF)   ← runway roll + climb, no mission upload
check_fn():
  wait for landed_state == IN_AIR
  set_mode(PlaneMode.GUIDED)    ← switch back for DO_REPOSITION navigation
```

- `approach_heading` is computed in `GuidedWaypointPlan.__init__` from the last trajectory leg: `math.degrees(math.atan2(dx, dy)) % 360` (ENU frame: `atan2(East, North)` = compass bearing). Stored as `autoland_dir_off` in the plan spec.
- `AUTOLAND_DIR_OFF` **must** be set before ground speed exceeds 5 m/s in TAKEOFF mode — ArduPlane captures `initial_direction = gps.ground_course() + AUTOLAND_DIR_OFF` exactly once. After takeoff the stored direction is frozen.
- `home_heading` (= SITL spawn heading) is threaded through `sim.py → logic config → Logic._initialize → Logic._build_plan → plan.bind(..., home_heading) → Step.home_heading`.

### Navigation — `PlaneGoTo` (`navigation.py`)

Uses `COMMAND_INT` with `Cmd.DO_REPOSITION` (192) — the only command ArduPlane processes for lat/lon in GUIDED mode. `SET_POSITION_TARGET_GLOBAL_INT` is ignored for lat/lon by fixed-wing.

- `wp_margin` default: 90 m (must exceed `WP_LOITER_RAD = 80 m`; plane loiters at that radius and never gets closer to the center).
- `nav_wps = wps[1:-1]` — skips home (first WP) and last WP (landing target) to avoid erratic first-step and redundant final navigation.

### Landing — `PlaneLand` (`land.py`)

```
exec_fn():
  COMMAND_INT DO_SET_HOME → relocates HOME to land_wp position (AUTOLAND targets HOME)
  PARAM_SET AUTOLAND_WP_DIST  (if autoland_wp_dist is not None)
  PARAM_SET AUTOLAND_WP_ALT   (if approach_alt is not None)
  set_mode(PlaneMode.AUTOLAND)
check_fn():
  poll EXTENDED_SYS_STATE until landed_state == ON_GROUND
```

- `approach_alt: float | None = None` — `None` uses `AUTOLAND_WP_ALT` from parm file (recommended).
- `autoland_wp_dist: float | None = None` — `None` uses `AUTOLAND_WP_DIST` from parm file (recommended).
- Parm file values for Zephyr: `AUTOLAND_WP_DIST=100`, `AUTOLAND_WP_ALT=14` (both `gazebo-zephyr.parm` and `plane-zephyr.parm`).
- AUTOLAND always generates a base leg (traffic pattern, 90° turn before final) — cannot be removed without AUTO mode. Best possible footprint with current mode.

### `home_heading` Threading

`GuidedWaypointPlan` needs the SITL spawn heading at step execution time to compute `AUTOLAND_DIR_OFF`. The chain:

1. `sim.py`: reads `home_heading = visualizer.gra_home(veh).heading`
2. Saves it as `"home_heading"` in `logic_config.json`
3. `Logic._initialize`: reads `config.get("home_heading", 0.0)` and passes it to `_build_plan`
4. `Logic._build_plan`: `plan.bind(gra_origin, mav_manager, home_heading)`
5. `Action.bind` / `Step.bind`: stores `self.home_heading`
6. `PlaneTakeOff.exec_fn()`: `autoland_param = (self._land_bearing - self.home_heading) % 360`

**`home_heading` per visualizer:**
- **QGC**: `vehicle.home.heading`
- **NoVis**: `(gra_origin.heading + vehicle.home.heading) % 360`
- **Gazebo**: `vehicle.home.heading`

Gazebo note: `--home lat/lon` must be `gra_origin` (not `gra_home`) because ArduPilot treats `--home` as the GPS position of world (0,0,0), and the Gazebo model spawns at `(veh.home.x, veh.home.y)`. The heading in `--home` is not used by Gazebo (ignored by the physics bridge), but `home_heading` in logic config must equal the Gazebo model compass heading = `vehicle.home.heading` (since `heading_to_yaw(H) = -radians(H)` with North-facing default model → actual compass heading = H).

`self.origin` (type `GRA`) is kept headingless. Heading is stored separately as `self.home_heading: float`.

> **Confidence:** Confirmed from source and ArduPilot firmware analysis (`mode_autoland.cpp`, `check_takeoff_direction()`)

---

## Step Execution Model

File: `simulator/planner/step.py`

- `Step.act()` calls `execute()` (once, on first call) then `check()` on each subsequent call.
- `exec_fn()` runs once; `check_fn()` is polled until it returns `True`.
- Keep `check_fn()` non-blocking: it is polled from Logic's main loop, so a blocking retry loop inside it freezes the plan (this caused the old `MISSION_COUNT` flood; see `SendMissionCount.check_fn()` for the polled-resend pattern).

> **Confidence:** Confirmed from repo (`simulator/planner/step.py:136-155`)

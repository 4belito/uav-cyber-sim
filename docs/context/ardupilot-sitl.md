# ArduPilot SITL & Gazebo Zephyr Model

## SITL TCP Port Binding Behavior

ArduPilot SITL with `--base-port N` binds **multiple** sequential TCP ports for its serial interfaces, not just N. Observed binding sequence for `--base-port 5760`:

| Port | Interface |
|---|---|
| 5760 | SERIAL0 (main MAVLink) |
| 5762 | SERIAL1 |
| 5763 | SERIAL2 |
| 5765 | SERIAL5 |

If any port SITL wants is already held (e.g. a stale Oracle ZMQ socket from another
kernel on 5765), SITL exits code 1 (`bind failed on port 5765 - Address already in
use`) right after briefly listening on 5760, so a client sees `EOF on TCP socket`.
(SERIAL5 is now redirected with `--serial5=tcpclient:` to the ADS-B injector's
`ADSB_SERIAL5`, so SITL no longer binds +5.)

How the simulator avoids this today:

- `Simulator._find_port_offsets` probes every port of a vehicle's block (our ports,
  the GCS telemetry window and SITL's own UDP ports) on both TCP and UDP, and skips
  the whole offset if any is busy. Verified 2026-12-04: with 5765 held, the vehicles
  took offsets 10/20/30 and flew normally. Ports in `TIME_WAIT` from a run seconds
  earlier, or a Jupyter kernel's own ZMQ ports (they can land on 9002/9003), also
  make it skip offsets; that is harmless.
- `clean()` stops every process any run launched, found by the `UAVSIM_OWNER_PID`
  marker in its environment (never by name), and frees only Gazebo's fixed master
  port 11345 with `fuser`. `Simulator.stop()` stops only its own run's processes,
  so runs in other kernels keep going (two headless runs in parallel verified
  2026-12-04).
- **Never probe a SITL port by connecting to it**: SITL exits when a client connects
  and immediately disconnects. `wait_for_port` checks LISTEN state with `ss -tlnH`
  (`is_port_listening`) instead, then waits `startup_delay=1.0` s so SITL finishes
  binding its serial ports before the first MAVLink connection.

> **Confidence:** Confirmed from SITL log output and 2026-12-04 runs.

---

## Parameter Files

| File | Purpose |
|---|---|
| `ardupilot/Tools/autotest/default_params/gazebo-zephyr.parm` | Upstream tuned params for the Gazebo Zephyr model |
| `ardupilot/Tools/autotest/default_params/plane-zephyr.parm` | Project-specific params for the (modified) Gazebo Zephyr |
| `simulator/params/vehicle.parm` | Additional per-vehicle params loaded at runtime |

`plane-zephyr.parm` is derived from `gazebo-zephyr.parm` but with modifications for the project's axis-aligned Gazebo model.

### Do not restrict MAVLink by GCS sysid

Don't put `MAV_GCS_SYSID` + `MAV_OPTIONS` bit 0 ("accept MAVLink only from the GCS
sysid") in a `.parm`. With `MAV_GCS_SYSID 1` + `MAV_OPTIONS 1`, ArduPilot ignores
QGC (sysid 255) entirely: no command acks, no mission download (verified
2026-12-04). Logic still works only because it talks as `connection_id(sysid)`,
which is 1 just for vehicle 1. These are today's names for the older
`SYSID_MYGCS` / `MAVn_OPTIONS`; this ArduPilot ignores the old names in a defaults
file, so setting them has no effect. If you try either, delete
`simulator/ardupilot_logs/veh_N/eeprom.bin` afterwards (see below).

> **Confidence:** Confirmed by SITL + QGC runs with both name sets (2026-12-04)

### ADS-B traffic is not forwarded to GCS links

Each vehicle receives the others as ADS-B traffic (`adsb_injector.py` →
SERIAL5, emitter type UAV). ArduPlane's default `MAVn_ADSB` stream rate is 5, so
a Zephyr re-broadcast every other vehicle as `ADSB_VEHICLE` on all its links,
and QGC drew an airplane icon on top of each copter (ArduCopter's default is 0).
`vehicle.parm` sets `MAV1_ADSB`…`MAV6_ADSB 0`; avoidance reads the internal
ADS-B list, not this stream. Verified with a listener on 14550: Zephyr sent the
copter's `ADSB_VEHICLE` before, nothing after (2026-12-04).

> **Confidence:** Confirmed from repo

## Gazebo Zephyr Model Structure

```
ardupilot_gazebo/models/gazebo-zephyr/
  physics/          ← physics model (SDF), meshes, textures
  ardupilot/        ← ArduPilot plugin + LiftDrag aerodynamics (includes physics/ at runtime)
  color_template/   ← Jinja2 templates; rendered per-color into runtime_models/
```

The **ardupilot** SDF includes the physics model and adds:
- `libLiftDragPlugin.so` plugins for wing, elevons, rudders, propeller blades
- `libArduPilotPlugin.so` bridge (FDM ports patched at runtime)

See `docs/context/gazebo-models.md` for the full color template system.

> **Confidence:** Confirmed from repo (refactored in plane-model branch)

## Axis Alignment (Project-Specific Change)

The project modified the Gazebo Zephyr model to align Gazebo and ArduPilot coordinate frames:

**In `ardupilot/model.sdf`:**
- Model pose: `<pose>0 0 0 0 0 3.141593</pose>` — 180° yaw rotation
- `<modelXYZToAirplaneXForwardZDown>0 0 0 3.141593 0 0</modelXYZToAirplaneXForwardZDown>`
- `<gazeboXYZToNED>0 0 0 3.141593 0 1.57079632</gazeboXYZToNED>`

**Consequence for `plane-zephyr.parm`:** the servo function mapping must be swapped vs upstream:
```
SERVO1_FUNCTION 78   # ElevonRight → flap_left_joint (channel 0, multiplier=-1)
SERVO2_FUNCTION 77   # ElevonLeft  → flap_right_joint (channel 1, multiplier=-1)
```
vs. `gazebo-zephyr.parm` which uses `77/78`. The 180° model rotation causes what Gazebo labels "left" to be physically "right" from ArduPilot's NED perspective.

> **Confidence:** Confirmed from current chat (template SDF read + channel mapping verified)

## Critical `plane-zephyr.parm` Parameters

### IMU Calibration (SITL requirement)
```
INS_ACCOFFS_* 0.001   # small non-zero so SITL sees IMU as calibrated
INS_ACCSCAL_* 1.001
INS_ACC2OFFS_* 0.001
INS_ACC2SCAL_* 1.001
INS_GYR_CAL   0      # skip gyro calibration
```
Without these, SITL may refuse to arm — the IMU is not recognised as calibrated.

> **Confidence:** Confirmed from repo (`gazebo-zephyr.parm` comment, confirmed in practice)

### Airspeed (disabled)
```
ARSPD_TYPE 0
ARSPD_USE  0
TECS_SYNAIRSPEED 1   # use GPS groundspeed as synthetic airspeed for TECS
```
No physical airspeed sensor in Gazebo. TECS still needs speed feedback; `SYNAIRSPEED` provides it via GPS.

> **Confidence:** Confirmed from repo

### TECS Tuning
```
TECS_PTCH_DAMP 0.0   # MUST be 0 — any positive value causes self-exciting phugoid oscillation
TECS_SPDWEIGHT 0.5   # pitch for altitude, throttle for speed
TECS_CLMB_MAX  5.0   # realistic climb rate limit for Zephyr
TECS_INTEG_GAIN 0.15
```

**`TECS_PTCH_DAMP` note:** values like 3.0 were tested and caused oscillation. At 20 deg/s pitch rate, `3.0 × (20×π/180)` ≈ 1.05 rad = 60° overcorrection — self-exciting, not damping.

> **Confidence:** Confirmed from current chat (comment in `gazebo-zephyr.parm`)

### Throttle Channel
```
SERVO3_FUNCTION 70   # throttle
SERVO3_MIN 1000
SERVO3_TRIM 1000
SERVO3_MAX 2000
THR_MIN 0            # no idle spin when armed
THR_PASS_STAB 0      # suppress throttle on ground
TKOFF_THR_SLEW -1    # unrestricted throttle during takeoff
TKOFF_THR_MINACC 0   # no minimum acceleration needed before throttle
```

> **Confidence:** Confirmed from repo

### Navigation (L1 Guidance) and Roll Controller

These must match the firmware defaults that `gazebo-zephyr` uses implicitly (it loads no `models/plane.parm`). `plane-zephyr` loads `models/plane.parm` first, so the values below must be explicitly overridden:

```
NAVL1_PERIOD  17     # firmware default (AP_L1_Control.cpp); matches gazebo-zephyr
NAVL1_DAMPING 0.75   # firmware default
WP_RADIUS     90     # firmware default (config.h: WP_RADIUS_DEFAULT=90)
                     # models/plane.parm sets 50 — must override to 90
RLL2SRV_TCONST 0.5  # firmware default; models/plane.parm sets 0.25 (2× too fast)
RLL2SRV_RMAX   0    # firmware default (unlimited); models/plane.parm sets 90
```

**`models/plane.parm` trap:** This file is loaded for `plane-zephyr` but NOT for `gazebo-zephyr`. It sets `WP_RADIUS=50`, `RLL2SRV_TCONST=0.25`, `RLL2SRV_RMAX=90`, and `NAVL1_PERIOD=15` — all of which diverge from Gazebo's firmware defaults. Every value must be explicitly overridden in `plane-zephyr.parm`.

**L1 lookahead at 11 m/s:** `17 × 11 / (2π) ≈ 30 m` (1.7× Zephyr min turn radius of ~12 m at 45° bank). Period=12 caused cross-track orbit at final approach; 17 converges cleanly.

**WP_RADIUS=90 on small missions:** With 100 m legs, 90 m acceptance radius leaves only 10 m of effective straight flight per leg — TECS never stabilises altitude or speed. For trajectory comparison between SITL and Gazebo, use legs ≥ 300 m.

> **Confidence:** Confirmed — firmware defaults read from source (`AP_L1_Control.cpp`, `AP_RollController.cpp`, `ArduPlane/config.h`); WP_RADIUS mismatch verified from log analysis

## Headless Equivalent of `gazebo-zephyr` (`plane-zephyr`)

The `gazebo-zephyr` frame has `external: True` in `vehicleinfo.py` — requires a running Gazebo instance. For pure SITL (no Gazebo), use the **`plane-zephyr`** frame defined in `vehicleinfo.py`:

```python
# ardupilot/Tools/autotest/pysim/vehicleinfo.py
"plane-zephyr": {
    "model": "plane-zephyr-elevon",   # triggers -elevon AND -zephyr in SIM_Plane.cpp
    "waf_target": "bin/arduplane",
    "default_params_filename": [
        "models/plane.parm",           # loaded first; most values overridden below
        "default_params/plane-zephyr.parm",
    ],
},
```

> **Confidence:** Confirmed from repo (`vehicleinfo.py`)

As with `copter-iris`, a seeded run with `plane-zephyr` (NoVis/QGC) and one
with `gazebo-zephyr` (Gazebo) are reproducible each, but are different
datasets for the same seed (`timing-and-reproducibility.md`, "Same seed,
different visualizers").

## Frame-String Routing: How SITL Selects the Physics Model

`SITL_cmdline.cpp` uses **prefix matching** (`strncasecmp(name, model_str, strlen(name))`) against its model table:

| Model string | Prefix match | Physics class |
|---|---|---|
| `plane-zephyr-elevon` | `plane` | `Plane::create` → `SIM_Plane.cpp` |
| `gazebo-zephyr` | `gazebo` | `Gazebo::create` → external physics |

**Consequence:** `SIM_Plane.cpp` is **never executed** during a Gazebo run. Changes to `SIM_Plane.cpp` (including the `-zephyr` branch) cannot affect `gazebo-zephyr` behaviour.

Within `SIM_Plane.cpp`, the frame string is checked with `strstr`:
- `-elevon` → enables elevon mixing
- `-zephyr` → overrides aerodynamic coefficients (see section below)
- `-heavy`, `-jet`, `-soaring` → other presets (unrelated)

> **Confidence:** Confirmed from `SITL_cmdline.cpp` and `SIM_Plane.cpp`

---

## SITL Physics Model: Zephyr Aerodynamic Coefficients

`SIM_Plane.cpp` defaults to **Skywalker 2013** aerodynamics (hardcoded in `SIM_Plane.h`). The `-zephyr` branch added to `SIM_Plane.cpp` overrides these with values derived from the Gazebo Zephyr LiftDragPlugin:

```cpp
// SIM_Plane.cpp — added after the -soaring block
if (strstr(frame_str, "-zephyr")) {
    mass = 1.9f;                       // model.sdf: wing(1.5)+prop(0.05)+flaps(0.2)+imu(0.15)
    thrust_scale = (mass * GRAVITY_MSS) / hover_throttle;
    coefficient.s           = 0.50f;   // LiftDragPlugin main wing area
    coefficient.b           = 1.50f;   // wingspan from model.sdf joint positions
    coefficient.c           = 0.333f;  // mean chord = s/b
    coefficient.c_lift_0    = 0.48f;   // cla*a0 = 3.7*0.13 (see formula below)
    coefficient.c_lift_a    = 3.7f;    // main-wing cla from LiftDragPlugin
    coefficient.c_drag_p    = 0.064f;  // cda from LiftDragPlugin
    coefficient.alpha_stall = 0.3391f; // stall angle (rad) from LiftDragPlugin
    coefficient.oswald      = 0.80f;   // lower efficiency for delta-wing AR≈4.5
}
```

**Skywalker vs Zephyr comparison:**

| Coefficient | Skywalker 2013 (SITL default) | Zephyr (Gazebo) |
|---|---|---|
| mass | 2.0 kg | 1.9 kg |
| s (wing area) | 0.45 m² | 0.50 m² |
| c_lift_a | 6.9 | 3.7 |
| c_lift_0 | 0.56 | 0.48 |
| c_drag_p | 0.10 | 0.064 |
| alpha_stall | 0.471 rad (27°) | 0.339 rad (19.4°) |
| AR | 7.85 | ~4.5 (delta wing) |

**Gazebo → SITL coefficient conversion:**

The Gazebo `LiftDragPlugin` formula is `CL = cla * (alpha + a0)` (a0 is *added*, not subtracted). The SITL `last_letter` formula is `CL = c_lift_0 + c_lift_a * alpha`. Mapping:
```
c_lift_0 = cla × a0  =  3.7 × 0.13  =  0.481 ≈ 0.48
c_lift_a = cla       =  3.7
```

**What TECS compensates for automatically:** differences in c_lift_0 and c_lift_a shift the trim AoA and pitch angle, but TECS adjusts throttle/pitch to maintain AIRSPEED_CRUISE regardless. The gross trajectory shape is the same; only fine details (cruise pitch angle, throttle set-point) differ.

**What TECS cannot compensate for:** moment coefficients (`c_l_*`, `c_m_*`, `c_n_*`) remain at Skywalker values — no Zephyr-specific data. These affect turn dynamics and stability margins but not the gross waypoint-to-waypoint path.

> **Confidence:** Confirmed — coefficients read from `ardupilot_gazebo/models/gazebo-zephyr/template/model.sdf` and `SIM_Plane.h`; SITL binary rebuilt and verified

---

## AUTOLAND Mode Parameters (Zephyr-Specific)

`AUTOLAND_WP_DIST` and `AUTOLAND_WP_ALT` are firmware defaults sized for full-size aircraft (400 m / 55 m). Both parm files override these for the Zephyr:

```
AUTOLAND_WP_DIST 100   # final approach starts 100 m before HOME
AUTOLAND_WP_ALT  14    # ≈ 8° glide slope (tan(8°) × 100 m ≈ 14 m)
```

**Derivation:**
- Minimum approach distance: TECS settling time ≈ 3 s × 11 m/s = 33 m + turn radius margin (~12 m at 45° bank) → hard floor ~50 m, comfortable at 75–100 m.
- Glide slope must stay within `PTCH_LIM_MIN_DEG = -10°`; 8° is within limits.
- Base leg (traffic pattern) is at `AUTOLAND_WP_DIST / 3 = 33 m` perpendicular — manageable.

**These appear in both `gazebo-zephyr.parm` and `plane-zephyr.parm`** — they are model-specific and must be kept in sync.

**Runtime override:** can be sent as `PARAM_SET` messages before AUTOLAND mode switch. In `PlaneLand`, `approach_alt` overrides `AUTOLAND_WP_ALT` and `autoland_wp_dist` overrides `AUTOLAND_WP_DIST`. Both default to `None` (use parm file).

**`AUTOLAND_DIR_OFF`:** offset added to the GPS ground course captured during TAKEOFF mode to set the approach heading. Must be set **before** takeoff (before ground speed exceeds 5 m/s in TAKEOFF mode). Set in `PlaneTakeOff.exec_fn()` as `(approach_heading - origin_heading) % 360`. After takeoff, this parameter has no effect on the stored `initial_direction`.

**Traffic pattern:** AUTOLAND always generates a base leg (90° turn before final). Cannot be removed without AUTO mode. With 100 m, the base leg is 33 m perpendicular — minimum viable footprint for this mode.

**`DO_SET_HOME` yaw has no effect on AUTOLAND approach direction.** AUTOLAND uses `takeoff_state.initial_direction` (frozen at takeoff), not home yaw. Only `AUTOLAND_DIR_OFF` (set pre-takeoff) changes the approach bearing.

> **Confidence:** Confirmed from ArduPilot source (`mode_autoland.cpp`, `check_takeoff_direction()`) and ArduPilot Discourse AUTOLAND thread.

---

## Fork Command-Line Flags

The ArduPilot submodule carries SITL-only patches. Each one is inactive unless
its flag is given (`--active-serial` by every QGC run, the others by seeded
runs). A binary built before them rejects the flags and exits: rebuild from
the submodule. See
`timing-and-reproducibility.md` for how they are used.

| Flag | Code | Effect |
|---|---|---|
| `--clock-gate HOST:PORT:PID` | `SITL/SIM_ClockGate`, `SIM_Aircraft` | Waits for the conductor's grant in `Aircraft::time_advance` |
| `--seed N` | `AP_Math` | Seeds SITL's noise generator. `0` keeps the default sequence; `1` does not |
| `--active-serial N` | `SITL/SIM_ActiveSerials`, `GCS_Common.cpp` | Marks SERIALn's MAVLink channel active from boot (repeatable) |
| *(under a gate)* | `AP_Logger_File` | Opens the arming log synchronously instead of waiting on the IO thread |

### A MAVLink channel is "active" only after it receives a packet

`packetReceived` sets `mavlink_active` for the channel. `send_to_active_channels`
skips inactive channels, and it carries the `PARAM_VALUE` announcement that
every `AP_Param::save` makes (`param_index` = -1, which encodes as 65535) and
the ADS-B avoidance `COLLISION` message. `STATUSTEXT` also goes to *streaming*
channels, so it gets through anyway. A receive-only link such as the QGC
relay would therefore never see parameter changes. `--active-serial 1` fixes
that without anything being sent to SITL. Verified 2026-12-05: on a plane run
the relay received `TKOFF_ALT` and `AUTOLAND_DIR_OFF` announcements.

### Copter's default stream rates are 0 except on SERIAL0

Copter's `MAVn_*` defaults are 0 for `POSITION` and `EXTRA1`–`EXTRA3` on every
channel but the first. A link that never sends `REQUEST_DATA_STREAM` gets
heartbeats only. `simulator/params/qgc_view.parm` sets `MAV2_*` rates for the
QGC link on SERIAL1. Channel numbers count the MAVLink serials in order,
and `MAVn_` counts from 1: SERIAL0, 1, 2, 5 → channels 0–3 → `MAV1_`…`MAV4_`
(SERIAL3 and SERIAL4 are GPS). SERIAL1 is always the second MAVLink serial, so
`MAV2_` doesn't move if other serials change. A higher serial's mapping would.

### Other SITL facts found on the way

- **GPS date and time come from the wall clock** unless `--start-time=UNIX_S`
  is given. They show up in `SYSTEM_TIME` and GPS messages. Seeded runs pass a
  fixed value (see `SEEDED_START_TIME` in `sim.py`).
- **SITL's `--param` option is broken in this tree.** Put values in a
  `--defaults` file instead.
- **A `tcpclient` serial retries every 1 s and blocks SITL meanwhile.** Have
  the listener up before SITL starts (the vehicle launcher waits for the
  ADS-B injector to listen on `ADSB_SERIAL5` before starting SITL).

> **Confidence:** Confirmed from ArduPilot source and runs, 2026-12-05

---

## `eeprom.bin` Parameter Caching

ArduPilot SITL persists parameters to `simulator/ardupilot_logs/veh_N/eeprom.bin` between runs. If you change `.parm` files but SITL still uses old values, delete `eeprom.bin`:

```bash
rm simulator/ardupilot_logs/veh_*/eeprom.bin
```

This forces ArduPilot to reload all parameters from scratch on next launch.

> **Confidence:** Confirmed from current session

---

## JSON Model Files and ROMFS (Multicopter Frames)

Multicopter SITL physics can be overridden via a JSON file without modifying C++ source — unlike `SIM_Plane.cpp` which requires recompilation for aerodynamic coefficient changes.

**Model string format:** `"<frame_type>:@ROMFS/models/<name>.json"` e.g. `"x:@ROMFS/models/iris.json"`

**Critical gotcha — ROMFS is compiled in:** `@ROMFS/` paths are embedded into the binary at build time via `ap_romfs_embedded.h`. Adding a new JSON file after the binary was compiled will cause a `PANIC: <name>.json failed to load` crash.

**Absolute paths don't work as a bypass:** `AP_Filesystem_posix.cpp:map_filename()` strips the leading `/` from all paths in SITL mode, turning `/abs/path/file.json` into a relative path that fails to resolve.

**Auto-rebuild fix** (implemented in `simulator/external/sitl.py`): `_romfs_json_newer_than()` compares the mtime of every `*.json` in `ardupilot/Tools/autotest/models/` against the binary. `ensure_sitl_built` triggers a waf rebuild automatically when any JSON is newer. No manual action needed after adding or editing JSON model files.

JSON models live in `ardupilot/Tools/autotest/models/` (same directory as `Callisto.json`, `freestyle.json`).

> **Confidence:** Confirmed — crash reproduced, POSIX map_filename source read, auto-rebuild implemented and verified

---

## `_dump_critical_params` (logic.py)

Function at `simulator/logic.py:70–116`.

Requests named parameters from ArduPilot after startup and logs them between `=== PARAM DUMP START ===` and `=== PARAM DUMP END ===`. Used for post-run verification that the correct parm file was loaded. Results appear in `simulator/logs/logics/logic_N.log`.

> **Confidence:** Confirmed from repo

# MAVLink Routing & Port Architecture

## Port Map (from `simulator/config.py`)

Ports are split into two enums so the two kinds never interleave.

### `VehPort` — per-vehicle (`base + the vehicle's offset`)

Names follow `<OWNER>_<CONTENT>`: the process that opens (binds) the port, then
what it carries. The owner is the listener, except on the ZMQ publish ports
(`LOGIC_ADSB`, `LOGIC_RID`, `ORC_RID`), where the publisher binds and sends.
The token `ADSB` names the ADS-B injector (it listens on `ADSB_SERIAL5`).

| Constant | Value | Description |
|---|---|---|
| `VehPort.ARP_SERIAL0` | `5760 + offset` | ArduPilot SITL TCP port (Logic ↔ SITL) |
| `VehPort.LOGIC_ADSB` | `5761 + offset` | ADS-B beacons, ZMQ PUB (Logic → ADS-B injector) |
| `VehPort.ARP_SERIAL1` | `5762 + offset` | ArduPilot SERIAL1 (TCP, auto-opened by SITL); read by the seeded QGC relay |
| `VehPort.ARP_SERIAL2` | `5763 + offset` | ArduPilot SERIAL2 (TCP, auto-opened by SITL) |
| `VehPort.LOGIC_RID` | `5764 + offset` | Remote ID, ZMQ PUB (Logic → Oracle) |
| `VehPort.ORC_RID` | `5765 + offset` | Remote ID, ZMQ PUB (Oracle → Logic) |
| `VehPort.LOGIC_CMD` | `5766 + offset` | Command listener: owner GCS or MITM → Logic (UDP) |
| `VehPort.MITM_TELEM` | `5767 + offset` | MITM telemetry listener — only when MITM enabled |
| `VehPort.MITM_CMD` | `5768 + offset` | MITM command listener — only when MITM enabled |
| `VehPort.ADSB_SERIAL5` | `5769 + offset` | ADS-B into SITL SERIAL5 (TCP; injector listens, SITL `tcpclient`) — **seeded runs only**, in place of socat |

> Every `VehPort` now sits inside the vehicle's own one-stride-wide block
> (`5760 + offset` .. `5769 + offset`), MITM included, so one vehicle's ports can
> never reach another's however many vehicles run. The MITM ports are reserved
> with the block but only bound when a MITM is enabled.

### The block is shared with ArduPilot

SITL listens on `base_port + N` for every serial it leaves as TCP
(`_serial_path[]`, `AP_HAL_SITL/SITL_State.h`), so the vehicle's block is not
ours alone. The TCP/UDP split below is **load-bearing**: our TCP users sit only
on slots SITL leaves free, and the slots SITL does use we take as UDP — a UDP
bind and a TCP listen on the same number do not conflict.

```text
slot | ours                  | SITL serial (TCP)
 +0  | ARP_SERIAL0   tcp     | SERIAL0
 +1  | LOGIC_ADSB/zmq tcp    | -
 +2  | ARP_SERIAL1   tcp     | SERIAL1 (seeded QGC relay)
 +3  | ARP_SERIAL2   tcp     | SERIAL2
 +4  | LOGIC_RID/zmq tcp     | -
 +5  | ORC_RID/zmq   tcp     | SERIAL5 -> freed by --serial5=uart: (free)
     |                       |   or tcpclient:ADSB_SERIAL5 (seeded)
 +6  | LOGIC_CMD     udp     | SERIAL6
 +7  | MITM_TELEM    udp     | SERIAL7
 +8  | MITM_CMD      udp     | SERIAL8
 +9  | ADSB_SERIAL5  tcp     | - (seeded runs only)
```

Moving a ZMQ port onto a TCP serial slot, or +6/+7/+8 to a TCP transport, would
collide with SITL. `_ports_available` therefore probes **both** transports.

`SitlPort` holds the ports SITL claims per vehicle entirely on its own — `RCIN`
5501, `FG_VIEW` 5503, `SIM_OUT`/`SIM_IN` 9002/9003 (Gazebo), `IRLOCK` 9005, all
UDP. `-I N` adds `10*N` to each while it is at its default
(`SITL_cmdline.cpp:401-421`) and we override none, so they stride exactly like
`VehPort` and are reserved with the block even though nothing of ours binds them.

> **Why `SITL_INSTANCE_STRIDE` must be 10.** ArduPilot hardcodes it: `--instance|-I N`
> *"adds 10\*instance to all port numbers"*. `Simulator` derives the SITL
> instance as `port_offset // SITL_INSTANCE_STRIDE`, so any other stride desyncs a vehicle
> from its own SITL. `--base-port` suppresses the instance offset for the serial
> block (`if (_base_port == BASE_PORT)`), which is why the two do not double up.

### `GCS_TELEM_WINDOW` — a *window* per vehicle

| Constant | Value | Description |
|---|---|---|
| `GCS_TELEM_WINDOW` | `20000 + k + offset` | Telemetry: Logic → the vehicle's *k*-th GCS (UDP) |

Not a `VehPort`: every member there is **one** port per vehicle, whereas a
vehicle takes several ports here — one per GCS monitoring it.

### `SimPort` — one per simulation

| Constant | Value | Description |
|---|---|---|
| `SimPort.QGC_TELEM` | `14550` | QGroundControl UDP port — **fixed**, set by QGC itself. Senders: each SITL (free runs) or the relay (seeded runs) |
| `SimPort.ORC_DONE` | `14560` | ZMQ ROUTER/DEALER for the Oracle done signal (free runs; seeded runs learn mission end from clock departures) |
| `SimPort.ORC_CLOCK` | `14561` | Conductor, UDP, every clocked process ↔ Oracle — **seeded runs only** (see `timing-and-reproducibility.md`) |

> Offsets are multiples of `SITL_INSTANCE_STRIDE` (10), so a vehicle's window is
> exactly wide enough before the next vehicle's begins — which is why
> `SITL_INSTANCE_STRIDE` = **10 GCSs** is the ceiling on how many may monitor one vehicle
> (`_assign_telem_ports` raises past it). The window is claimed atomically with
> the rest of the vehicle's block and every port is derivable from its offset,
> so there is no separate pool and no privileged "first" listener.

> **The two groups exclude each other, in both directions.** A port search picks
> by probing but never *holds* what it picks (the probe socket closes at once)
> and nothing has launched yet, so probing alone cannot see the other group.
> `launch()` therefore claims the `SimPort`s **first** — there are only a few and
> QGC's is immovable — then passes them as `reserved` to the vehicle search,
> which rejects any offset whose block would touch one. Without this a vehicle's
> `MITM_TELEM` reaches QGC's 14550 at ~556 vehicles and silently steals it.

> **Confidence:** Confirmed from repo (`simulator/config.py`, `simulator/sim.py`)

## Full Communication Diagram

```
                     TCP 5760+offset
ArduPilot SITL  ←────────────────────→  Logic
      │                                    │
      │  (telemetry forwarded by Logic)    │  UDP 20000+k+offset (telemetry)
      │                                    ├──────────────────────────────→ GCS
      │                                    │
      │                                    │  UDP 5766+offset  (commands)
      │                                    ←────────────────────────────── GCS
      │
      │  UDP 14550 (udpclient)
      └──────────────────────────────────→ QGroundControl
```

### Telemetry path (SITL → GCS)

`MAVLinkManager` reads every message from SITL on `ap_conn` (TCP 5760). Messages whose
type is in `_GCS_TELEMETRY_TYPES` are forwarded to `cs_conn` (`udpout:20000+k`), which the GCS
receives. Forwarded types: `HEARTBEAT`, `GLOBAL_POSITION_INT`, `MISSION_CURRENT`,
`STATUSTEXT`, `VFR_HUD`, `ATTITUDE`, `SYS_STATUS`.

### Command path (GCS → SITL)

The owner GCS creates a UDP sender on `VehPort.LOGIC_CMD` (5766 + offset). Logic creates a
matching UDP receiver and runs a `GCSCommandForwarder` thread
(`simulator/runtime/vehicle/gcs_cmd_forwarder.py`) that forwards whitelisted commands
from the GCS to ArduPilot on `ap_conn`. Whitelisted types: `MISSION_COUNT`,
`MISSION_ITEM_INT`, `MISSION_ITEM`, `MISSION_REQUEST_LIST`, `MISSION_CLEAR_ALL`,
`MISSION_ACK`, `COMMAND_LONG`, `COMMAND_INT`, `SET_MODE`.

> **Note:** `LOGIC_CMD` is **not** a heartbeat channel. Logic opens the receiver with
> `wait_hb=False` so it doesn't block waiting for a heartbeat that will never arrive.

### QGC path (SITL → QGC, direct; free runs)

ArduPilot is the **UDP client** (`--serial6 udpclient:127.0.0.1:14550`). QGC is the UDP
server on port 14550. **All SITL instances share the same QGC port.** Logic and QGC are
independent links — Logic cannot inject messages into the QGC link via ArduPilot.

> **Confidence:** Confirmed from repo (`simulator/visualizer/QGroundControl/qgc.py`, `simulator/config.py`)

### QGC view-only relay (seeded runs)

In the free link, QGC writes into SITL on wall time: heartbeats,
`REQUEST_DATA_STREAM`, `COMMAND_LONG`, FTP, `PARAM_REQUEST_LIST`, and about 30
`TERRAIN_DATA` per second per vehicle. That traffic is an unclocked input. In a
seeded run (`QGC.read_only`, set by `Simulator.launch`), the link is made
physically one-way, with a relay between SITL and QGC:

```text
free:    SITL SERIAL6 ──UDP──────────────────────> QGC   (QGC_TELEM)
seeded:  SITL SERIAL1 ──TCP──> relay ──UDP──────> QGC   (QGC_TELEM)
             ARP_SERIAL1 + offset
             (one per vehicle)                    (one for all vehicles)
```

| Port | Role | Used in |
|---|---|---|
| `VehPort.ARP_SERIAL1` | Relay **input**: SITL's SERIAL1 TCP listener, one per vehicle | seeded runs |
| `SimPort.QGC_TELEM` | QGC's **input**: where QGC receives every vehicle's telemetry | both modes |


- **SITL side.** SITL gets `--serial1 tcp:2`, a TCP listener on
  `ARP_SERIAL1`. That is also SITL's default (`SITL_State.h`), but it is stated
  explicitly so the port doesn't depend on the default. SERIAL1 is otherwise
  unused (free runs send to QGC from SERIAL6), so the relay needs no port of
  its own. SITL also gets `--active-serial 1` (see `ardupilot-sitl.md`).
  `qgc_view.parm` is added to its `--defaults`, to turn on `MAV2_*` stream
  rates.
- **The relay.** `ViewerRelay` (`simulator/visualizer/QGroundControl/relay.py`)
  is a thread in the Simulator process. It connects to each SERIAL1 and
  forwards every whole MAVLink packet as one UDP datagram to `QGC_TELEM`, from
  one socket per vehicle. It **never writes to SITL**.
- **QGC's input.** Everything QGC sends is dropped, except two reads that the
  relay answers itself, as the vehicle (`srcSystem = connection_id(sysid)`):
  - **Mission download** (`MISSION_REQUEST_LIST`, `MISSION_REQUEST(_INT)`),
    answered from the plan's mission file: the same items Logic uploads.
    Fence and rally get count 0. So the free mode's mission poll is not needed.
  - **Parameter download** (`PARAM_REQUEST_LIST`/`_READ`), answered from a
    snapshot (`param_snapshot.py`, below).
- **Cleanup.** `Simulator.stop()` stops the relay, and starting a new relay
  stops a leftover one.

QGC behaviors that forced this design (2026-12-05, QGC + relay runs):

- **QGC downloads the mission only after its parameter download ends.** With no
  parameter answer, it never asked for the mission (watched for 150 s).
- **With an incomplete parameter list, QGC opens "Vehicle Setup"** instead of
  the map: it judges calibration and radio setup from the parameters.
  Answering only `MAV_SYSID` caused exactly this.
- **Hence the full parameter snapshot.**
  - A throwaway SITL runs outside the clock, in a temp dir, on a free instance
    ≥ 60. It uses the same binary, model and defaults stack, plus
    `qgc_view.parm`.
  - It downloads every parameter (1,386 for copter, 1,431 for plane, about
    2 s).
  - The list is cached in `~/.cache/uav-cyber-sim/qgc_params/<key>.json`.
    The key hashes the binary (path, size, mtime) and each defaults file's
    contents.
  - Each vehicle gets its own `MAV_SYSID`.
  - The relay updates its copy from every `PARAM_VALUE` that SITL announces
    on SERIAL1.
- **Waypoints appear about 20–30 s after QGC starts**, the time QGC's own
  startup timeouts take.
- **Limits:**
  - QGC shows the *planned* mission, not the one on board (the free link never
    re-downloads either);
  - nothing can be commanded from QGC.

Proof: seed 7 with QGC gives the same data files as seed 7 with NoVis, for
copter and plane. In one copter run, 18,440 packets went to QGC, 1,338 came
from QGC and were dropped, and nothing reached SITL. `tests/test_qgc_relay.py`
covers forwarding, the mission and parameter answers, and parameter tracking.

> **Confidence:** Confirmed by runs and screenshots, 2026-12-05

## Vehicles with Zero, One or Many GCSs

A vehicle may be monitored by **any number of GCSs, including none**
(`SimVehicle.gcss` / `SimGCS.vehicles`, linked through `SimGCS.add_vehicle` or
`SimVehicle.assign_gcs`). Two consequences fall out of that, both handled by
`Simulator.launch()`:

### Process ownership

The GCS process is what spawns a vehicle's OS processes (SITL, socat, ADS-B
injector, Logic, MITM), so exactly one component must own each vehicle:

- **First GCS in `veh.gcss` owns it.** Its `VehicleConfig["launch"]` is `True`;
  it launches the processes and terminates them when the vehicle finishes.
- **Every other GCS gets `launch: False`** and only attaches to the running
  vehicle. Its `VehicleRuntime.processes` is empty, so the teardown path is a
  natural no-op.
- **A vehicle with no GCS is launched by the `Simulator` itself**
  (`_launch_unassigned_vehicles`), keeping its handles in
  `Simulator.unassigned_procs`.

Both paths call the same `simulator/runtime/vehicle_launcher.py::launch_vehicle`.

### One telemetry listener per (vehicle, GCS)

A UDP port has a single binder, so the vehicle's GCSs cannot share one:

- The vehicle's *k*-th GCS takes `GCS_TELEM_WINDOW + k + offset`
  (`Simulator._assign_telem_ports`), capped at `Simulator.max_gcss_per_veh`.
  The list is aligned index-by-index with `veh.gcss` and reaches each GCS as
  `VehicleConfig["telem_port"]`.
- Logic receives the whole list as `LogicConfig["gcs_telem_ports"]` and fans the
  telemetry out to all of them (`MAVLinkManager.gcs_conns`). With a MITM
  interposed Logic still writes one stream to `MITM_TELEM`, and the **MITM** does
  the fan-out (`--telem-ports`, one `telem-ack` backflow relay per GCS).

The **command** direction needs no fan-out: every GCS sends to the one
`LOGIC_CMD + veh_offset` (or `MITM_CMD`) receiver.

### Mission completion

Logic blocks on a `COMMAND_ACK` for its `LOGIC_DONE` `STATUSTEXT`, so
`send_done_msgs` walks **every** telemetry link — a vehicle watched by several
GCSs only finishes once they have all seen it. With **no** GCS the step is
skipped entirely; the vehicle still reports `DONE` to the Oracle over ZMQ from
`RIDManager.stop()` (identity `log-<sysid>`), so Oracle shutdown is unaffected.

> **Confidence:** Confirmed from repo (`simulator/sim.py`, `simulator/gcs.py`,
> `simulator/logic.py`, `simulator/mitm.py`)

## GCS Intervention API

`Simulator.intervention` accepts a dict that is serialized into the GCS config JSON:

```python
simulator.intervention = {
    "trigger_seq": 3,       # fire when MISSION_CURRENT.seq >= this value
    "target_lat": ...,      # DO_REPOSITION target (degrees)
    "target_lon": ...,
    "target_alt": ...,      # metres (relative)
}
```

`GCS._monitor_vehicle` polls MISSION_CURRENT in its single recv loop. When the trigger
fires once, `GCS._send_intervention` sends `SET_MODE(GUIDED, custom_mode=4)` +
`COMMAND_INT(MAV_CMD_DO_REPOSITION=192)` via `cmd_conn`. Logic's `GCSCommandForwarder`
picks these up on 5766 and forwards them to ArduPilot.

**MISSION_CURRENT seq mapping (ArduCopter AutoPlan, 3-waypoint example):**

| seq | Event |
|-----|-------|
| 0 | Home / sitting on ground |
| 1 | TAKEOFF active (climbing) |
| 2 | Flying to first nav WP |
| 3 | Flying to second nav WP ← typical intervention point |

> **Confidence:** Confirmed from `7-gcs_intervention_sanity.ipynb` run logs

## Man-in-the-Middle (MITM) Interposition

`simulator/mitm.py` runs a per-vehicle proxy that sits transparently between the
GCS and the vehicle's Logic. Enabled via `vehicle.mitm = InterventionStrategy(...)`
(a typed `MITMStrategy`, `None` by default). When set:

- Sim writes `mitm=True` into the logic config and `mitm` + `mitm_cmd` into each
  `VehicleConfig`. The MITM process is launched by the vehicle's owner in
  `simulator/runtime/vehicle_launcher.py::launch_vehicle` (first, so its listeners
  are bound before Logic/GCS start sending) and tracked in
  `processes[SimProcess.MITM]`, so existing cleanup terminates it.
- **Only the two senders are retargeted** — Logic's telemetry sender → `MITM_TELEM`,
  GCS's command sender → `MITM_CMD`. The receivers (telemetry `20000+k`, `LOGIC_CMD` 5766)
  are unchanged, so the endpoints are otherwise unaware of the interposition.

```
telemetry:  Logic --MITM_TELEM(5767)--> [MITM] --telem(20000+k)--> GCS
commands:   GCS   --MITM_CMD(5768)-->   [MITM] --LOGIC_CMD(5766)--> Logic
```

**Each link is proxied bidirectionally.** The telemetry channel is not purely
downlink: the `LOGIC_DONE` → `COMMAND_ACK` handshake flows back over it. A naive
one-way forwarder would swallow the ACK and the sim would hang in
`send_msg_until_ack`. So the MITM runs four `_Relay` threads — `downlink` and
`uplink` carry the strategy hooks; `telem-ack` and `cmd-reply` are transparent
backflow. Messages are forwarded as raw bytes (`dst.write(msg.get_msgbuf())`)
for true transparency; a strategy that synthesises a message has it re-packed
with the relay's own encoder so a destination connection's parser is never
touched from two threads.

**Strategy seam:** `simulator/runtime/mitm/strategies.py` defines `MITMStrategy`
with `on_downlink(msg)` / `on_uplink(msg)` → return msg (forward), modified msg,
or `None` (drop), plus `bind(ctx)` which hands the strategy a `MITMContext` for
**originating** traffic (`inject_to_logic` / `inject_to_gcs`). This mirrors
`Plan`/`PlanSpec` (`simulator/planner/plan.py`): each concrete strategy takes
**typed constructor kwargs** and builds its own `self._spec = MITMSpec(
strategy_class=..., kwargs={...})`; `Simulator._build_veh_config` serializes
`vehicle.mitm.get_spec().to_dict()` into the proxy's `--spec '<json>'` arg, and
`MITMStrategy.build(spec)` reconstructs the strategy object subprocess-side via
a `_REGISTRY` keyed by `strategy_class` — falling back to `passthrough` with a
warning on an unknown name. New attacks subclass `MITMStrategy` and decorate
with `@MITMStrategy.register("name")`; a notebook constructs one directly
(`InterventionStrategy(Intervention(...))`) and assigns it to `vehicle.mitm`.
`Simulator._build_veh_config` also passes the run's geodetic origin to the proxy
(`--gra-origin '<json>'` → `MITMContext.gra_origin`), so a strategy that reuses
the planner machinery can resolve ENU waypoints exactly as the GCS does.

**Built-in strategies:**

| Name | Behavior |
|---|---|
| `passthrough` | Forward everything unmodified (default). |
| `blackout` | Drop all uplink commands and all downlink telemetry **except** `HEARTBEAT` (GCS blocks on `wait_heartbeat` at startup) and the `LOGIC_DONE` STATUSTEXT (GCS completion). Attacker keeps the link looking alive while blinding the operator. |
| `intervention` | Run a real GCS `Intervention` (a `Trigger` + guided `InterventionPlan`) from the MITM position. `bind()` builds the same `InterventionRunner` the GCS uses, pointed at the proxy's Logic-facing command link (`MITMContext.command_conn`, srcSystem 255) with `source="MITM"`; `on_downlink` feeds relayed telemetry to it and ticks it each message. Commands are GCS-spoofed; telemetry still passes through (visible hijack). With a `MissionTrigger` it takes control and keeps it; with a `ProximityTrigger` it hands control back when the condition clears — identical semantics to a GCS `GCSIntervention` (`gcs.add(GCSIntervention(...))`). |
| `spoof_gcs` | Watch `MISSION_CURRENT` on the relayed downlink; once `seq >= trigger_seq`, inject one fabricated `GLOBAL_POSITION_INT` (`spoof_lat/lon/alt`), spoofed with `srcSystem = sysid` (looks vehicle-origin), toward the GCS connections selected by `target_mask` (bit *i* = GCS at position *i* in `veh.gcss`; bit 0 is the owner). Real telemetry still reaches every GCS unmodified — the downlink relay fans one message out to all of them, so this can't suppress it per-target, only add a spoofed report alongside it. |
| `spoof_owner_gcs` | Same as `spoof_gcs` but always targets index 0 (the owner) regardless of `target_mask`. |

> **Why blackout must keep HEARTBEAT/LOGIC_DONE:** the GCS's `_launch_vehicle`
> calls `conn.wait_heartbeat()` (blocks at startup) and `_monitor_vehicle` only
> exits on `LOGIC_DONE`. Dropping either deadlocks the run.

> **`MITMContext.to_gcs` carries every monitoring GCS**, index-aligned with
> `veh.gcss` (see "Vehicles with Zero, One or Many GCSs" above), not just the
> owner. `inject_to_gcs(msg, indices)` writes only to the given positions, and
> uses a `srcSystem=sysid` encoder (distinct from `inject_to_logic`'s
> `srcSystem=255`) since spoofed telemetry should look vehicle-origin, not
> GCS-origin.

> **Confidence:** Confirmed — passthrough, blackout, and the earlier bespoke
> hijack all verified end-to-end against the real proxy (downlink/uplink/backflow
> forwarding, blackout suppression with heartbeat+LOGIC_DONE passthrough, hijack
> injection of SET_MODE+DO_REPOSITION at the trigger seq). The `hijack` strategy
> has since been replaced by `intervention`, which drives the shared
> `InterventionRunner` from the MITM; the runner itself is confirmed on the GCS
> side (`5-GCS_intervention_*`). Notebooks `8-mitm_passthrough`, `8-mitm_blackout`,
> `8-mitm_hijack`, `11-mitm_hijack_fleet`, `12-mitm_hijack_fleet_random`.
> `spoof_gcs`/`spoof_owner_gcs` are verified at the unit level (target-index
> selection, srcSystem, message content via a fake-connection harness) but not yet
> run end-to-end through a full SITL simulation — see `13-mitm_spoof_gcs.ipynb` /
> `14-mitm_spoof_owner.ipynb`.

## QGC InitialConnectStateMachine Timing

When QGC connects, it runs a state machine that:
1. Downloads parameters (near-instant once `~/.config/QGroundControl/ParamCache`
   holds this firmware's set; ~10–30 s on a first connect)
2. **Then** downloads the mission via `MISSION_REQUEST_LIST`

QGC **never retries** a mission download if it receives `MAV_MISSION_DENIED`. This is hardcoded and not configurable via ini.

> **Confidence:** Confirmed from current chat (ArduPilot source + QGC binary analysis)

## QGC Downloads the Mission Only Once

QGC reads a vehicle's mission only in `InitialConnectStateMachine`
(`_stateRequestMission`). Nothing re-triggers `PlanManager::loadFromVehicle`:
`MISSION_CURRENT` only moves the current index (its `total`/`mission_id` are not
compared), and `MISSION_ACK`, `HEARTBEAT`, `STATUSTEXT` do not reload. Unsolicited
`MISSION_COUNT` is ignored outside a QGC transaction. So whatever mission is on
the vehicle when QGC first connects is what the map shows for the whole run.

With QGC already up, its mission request beat Logic's upload (`count: 0`, no
waypoints) for 1 copter; with 6 vehicles QGC was slower and got every mission.
That race is why waypoints appeared "in some notebooks".

**Fix (`simulator/visualizer/QGroundControl/qgc.py`):** when any vehicle flies an
`AutoPlan`, `QGC.launch()` starts a background thread that binds 14550 itself,
sends `MISSION_REQUEST_LIST` to each `AutoPlan` vehicle every 0.5 s and waits
until its `MISSION_COUNT.count` equals the mission file's item count (home
included; ArduPilot answers `DENIED` mid-upload), then closes the socket and
starts QGC (fallback after `mission_wait_s`, default 120 s). Polling is needed:
ArduCopter streams nothing but heartbeats on serial6 until a GCS requests
streams, so `MISSION_CURRENT` never arrives on its own. SITL's UDP serial is a
byte stream cut into datagrams, so the listener keeps one parser per sender
address. Verified 2026-12-04: QGC got `count: 6` for 1 copter and for all 6 of
the 4-GCS mix, waypoints drawn. Missions uploaded later (interventions,
ghost-mission attacks) are still not shown — QGC never downloads again.

> **Confidence:** Confirmed (QGC master `PlanManager.cc`/`MissionManager.cc` source + `PlanManagerLog` runs, 2026-12-04)

## ArduPilot `MissionItemProtocol` Behavior (Confirmed from Source)

File: `ardupilot/libraries/GCS_MAVLink/MissionItemProtocol.cpp`

| Scenario | ArduPilot behavior |
|---|---|
| `receiving=true` + get `MISSION_REQUEST_LIST` | Returns `MAV_MISSION_DENIED` |
| `receiving=true` + get `MISSION_REQUEST_INT` | Returns `MAV_MISSION_DENIED` |
| `receiving=false` + get `MISSION_REQUEST_INT` | **Serves the item directly via `get_item()`** — no "sending mode" check |
| `receiving=false` + get `MISSION_ACK` | Ignored |

Key insight: ArduPilot responds to `MISSION_REQUEST_INT` **even when not in "sending" mode**, as long as it is not currently receiving an upload (`receiving=false`).

> **Confidence:** Confirmed from repo (read `MissionItemProtocol.cpp:142-180`)

## `MISSION_CURRENT` and the `total` Field

ArduPilot populates `total` in `MISSION_CURRENT` broadcasts:
```cpp
// GCS_Common.cpp:677-697
mavlink_msg_mission_current_send(chan, seq, num_commands, mission_state, mission_mode);
```
`num_commands` = `mission.num_commands() - 1` (home excluded).

QGC v5.1.5 does **not** re-download when `total` changes: its debug logs show it
only updates the current-item index from `MISSION_CURRENT` (see "QGC Downloads
the Mission Only Once").

> **Confidence:** Confirmed from repo (`ardupilot/libraries/GCS_MAVLink/GCS_Common.cpp:677`); QGC behavior confirmed from QGC `MissionManagerLog`/`PlanManagerLog` output (2026-12-04)

## ArduPilot Echoes Logic's Own HEARTBEAT Back

Logic sends a HEARTBEAT to ArduPilot over its TCP link, and ArduPilot routes it
back to Logic. That echoed heartbeat has `base_mode=0` (disarmed), so stored as
"the vehicle's heartbeat" it makes a flying vehicle look disarmed (it once made
`CheckEndMission` end missions immediately). `MAVLinkManager` keeps only
autopilot heartbeats (`srcComponent == 1`), and `CheckEndMission` additionally
fires only on an armed→disarmed transition.

> **Confidence:** Confirmed; fix in `simulator/runtime/vehicle/mav_manager.py` and `monitoring.py`, verified 2026-12-04 (Zephyr AUTO: LAND active → disarm 46 s later)

## pymavlink `recv_match` Drops Non-Matching Messages

`conn.recv_match(type=X, blocking=False)` reads and **discards** every pending
message that is not `X` until it finds one or the buffer is empty. Two
`recv_match` calls for different types on the same connection therefore starve
each other (this once hid every `MISSION_CURRENT` from the GCS intervention
trigger). Use a single `recv_match()` loop that dispatches on
`msg.get_type()`.

> **Confidence:** Confirmed; `simulator/gcs.py` uses one dispatch loop, intervention verified 2026-12-04

## QGC UDPLink Multi-Host Behavior

QGC's `UDPLink` tracks all source addresses that send to port 14550. When QGC needs to respond (e.g., `MISSION_REQUEST_INT`), it sends to **all known hosts**. This means:
- If Logic opens a new UDP socket to QGC:14550 and sends `MISSION_COUNT`, QGC adds Logic's ephemeral port to its host list.
- Subsequent `MISSION_REQUEST_INT` from QGC goes to **both** ArduPilot's port and Logic's port.
- ArduPilot (not in `receiving` mode) will respond with `MISSION_ITEM_INT` directly from its mission store.

> **Confidence:** Confirmed from current chat (QGC source analysis + ArduPilot MissionItemProtocol confirmation)

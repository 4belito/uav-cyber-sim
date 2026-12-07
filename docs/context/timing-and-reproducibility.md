# Timing and Reproducibility (Seeded Runs)

`Simulator(seed=N)` makes a run reproducible: the same scenario and seed give
bit-identical data, whatever the machine load or wall pacing. `seed=None` (the
default) keeps the free-running mode, where every process runs on wall time,
exactly as before. Notebook `2-simple_sim_iris.ipynb` introduces it.

## Why free runs differ

ArduPilot's own noise generators start from fixed seeds, so one SITL fed the
same inputs at the same sim times flies the same flight. Free runs still differ
because *when*, in sim time, each MAVLink/ADS-B/Remote ID message arrives
depends on how the OS schedules the Python processes, and the closed loops
(GCS, avoidance, pursuit) amplify those differences.

## The conductor (`simulator/clock/`)

Conservative time management (HLA-style time-advance request/grant). One
conductor, a thread in the Oracle process on `SimPort.ORC_CLOCK` (UDP), holds
sim time. Each epoch of `clock_step_s` (default 10 ms) has three barrier phases:

1. **ADVANCE**: every simulator (each SITL, through the fork's
   `--clock-gate HOST:PORT:PID`) runs to `T + step`.
2. **DRAIN**: every software process (Logic, GCS, ADS-B injector, MITM proxy,
   Oracle) reads all pending input and sends nothing.
3. **ACT**: each handles that input and sends its outputs.

A message sent in one ACT is drained in the next epoch, so **every hop between
processes takes exactly one clock step**. The wall clock only paces the run
(`speedup`) and guards it (a silent participant raises `ClockStalled`); it
never changes a result.

| File | Role |
|---|---|
| `protocol.py` | 20-byte little-endian datagram, spoken by Python and the C++ SITL patch |
| `conductor.py` | The barrier, wall pacing, stall watchdog |
| `client.py`, `stepped.py` | `ClockClient`; `Stepped` components (`drain()`/`act(now_s)`) under `run_stepped` |
| `now.py` | Time source for decisions: wall clock in free runs, sim time once a client is installed |
| `participants.py` | Fixed participant ids by role (`ORACLE_PID`, `vehicle_pid`, `gcs_pid`), `derive_seed` |
| `zmq_link.py` | ZeroMQ links made complete per step (epoch marks), plus a pre-clock `Sync` so PUB/SUB drops nothing |

- **ZeroMQ needs the epoch marks.** A ZeroMQ send returns before its I/O
  thread writes it out, so "sent in ACT, drained next DRAIN" does not hold on
  its own.
- **Departures travel over the clock.** Each grant carries how many
  participants have left. A process that knows fewer asks for the rest
  (`ASK_DEPARTED`). The Oracle learns mission end from departures, so
  `ORC_DONE` is not used in seeded runs. With Gazebo only
  (`ClockSettings.stop_departed_simulators`), a departing SITL is also sent
  STOP right away, so it can release the shared world (see Gazebo below).
  Elsewhere it stays at its gate until the run ends: a copter-iris SITL let
  go early aborts with "Floating point exception", as every SITL does at the
  run's final STOP.
- **Seeds.** Every random stream gets `derive_seed(master, key, ...)`, which
  covers each SITL's `--seed` and the Oracle radio noise. The Oracle draws one
  generator per received beacon copy, keyed by (tx, rx, beacon time), so the
  noise never depends on the order it handles beacons in.
- **`--seed 0` reproduces an unseeded SITL; `--seed 1` does not.** glibc treats
  `srandom(0)` as `srandom(1)`.

## What a seeded run changes

- **Logic, the GCS, the injector and the MITM proxy are single stepped loops**,
  not forwarding threads. ADS-B reaches SITL over TCP (`VehPort.ADSB_SERIAL5`) in both
  modes; a socat PTY pair, used before, could not join the clock and
  deadlocked seeded startup (SITL opens SERIAL5 only after the clock starts,
  while the clock waited for the injector, which waited for socat).
- **GPS date and time are fixed.** SITL takes them from the wall clock at
  launch, which showed up as a `SYSTEM_TIME` difference between same-seed plane
  runs. Seeded runs pass `--start-time` for `SEEDED_START_TIME` (2026-01-01
  UTC). `Simulator(start_time=datetime(..., tzinfo=UTC))` overrides it, also in
  free runs. A datetime without a timezone is rejected, since it would mean a
  different instant on each machine.
- **The run manifest records it.** `simulator/data/manifest.json` gets a
  `clock` section with `seed`, `step_s`, `start_time` (ISO 8601) and the ArduPilot
  revision.

**The Doppler game is clocked too.** In seeded runs, the spoofer's
`PlaySpoofer` and the GCS's `ObserverGameController` call `GamePlayer.step()`
from their Logic/GCS clocked loops instead of starting the live replanning
thread. Each plan is requested from a fixed simulation-time snapshot, and the
clocked process waits for the worker's result before completing that step.
This makes game replanning repeatable within one physics backend; it does not
make Gazebo and ArduPilot SITL trajectories identical.

**MITM proxies are clocked too.** In a seeded run the proxy has no relay
threads: `_ClockedMITM` (`simulator/mitm.py`) reads every link in DRAIN and
forwards it all in ACT, link by link in a fixed order (downlink, uplink, then
the backflows), then lets the strategy act on sim time (`on_step`).

- **One more hop.** Like any process on the clock, the proxy adds one clock
  step to each message that passes through it.
- **Only where there is one.** A vehicle's MITM joins the clock only if the
  vehicle has a MITM (`vehicle_participants(sysid, mitm=True)`).
- **Retired with its vehicle.** Whoever takes the vehicle off the clock (its
  owner GCS, or its own Logic when no GCS owns it) evicts the MITM too.
- **The pursuit's Remote ID sniffer is stepped.** It syncs on the Oracle's
  feed before the clock starts and is then read once per step, so it sees
  exactly what the victim's Logic sees.

> **Confidence:** Confirmed from repo (`simulator/mitm.py`,
> `simulator/clock/participants.py`, `simulator/runtime/mitm/rid_sniffer.py`,
> commit `378feb1`). Reproducibility with a MITM has not been re-verified here.

## Not supported yet (rejected by `_check_seeded_scenario`)

This raises `NotImplementedError` rather than produce data that only looks
reproducible:

- `Oracle(network_sim=True)`.

## Same seed, different visualizers

A seed reproduces a run *within* one physics. The visualizer decides which
physics flies the vehicles, so the same scenario and seed give two datasets,
not three:

| Visualizer | Who simulates the flight | Same scenario + seed |
|---|---|---|
| `NoVisualizer` | ArduPilot's own SITL models (`copter-iris`, `plane-zephyr`) | dataset A |
| `QGC` | the same as `NoVisualizer`: QGC only watches, through a one-way relay | **bit-identical to A** |
| `Gazebo` | Gazebo's physics (`gazebo-iris`, `gazebo-zephyr` in the world) | dataset B: reproducible, **not equal to A** |

- **QGC = NoVis.** Nothing QGC does reaches a vehicle
  (`QGroundControl/relay.py` drops what it sends), so it cannot change a
  result. Confirmed: seed 7 gave the same hashes with QGC and NoVis, for
  copter and plane.
- **Gazebo ≠ NoVis.** `Model.IRIS` and `Model.ZEPHYR` map to different SITL
  frames per visualizer (`veh.model(visualizer.name)`).
  - **Physics:** with Gazebo, SITL takes position, velocity and IMU from
    Gazebo's world; ArduPilot's own model is not used.
  - **Thrust:** Gazebo drives the rotors with a PID motor loop; the headless
    model uses linear thrust.
  - **Time step:** the world steps at its `max_step_size` (1 ms), not at
    SITL's own frame rate.
  - **IMU:** in seeded runs the plugin computes the IMU itself (see Gazebo
    below).

  ArduPilot's sensor noise uses the same derived seeds in both cases. It is
  applied on top of different flights, so no value lines up. Confirmed: the
  same two-copter scenario, seed 7, gave hash `19b26378…` with Gazebo and
  `b350e25f…` with NoVis.
- **Plots still look alike.** The headless frames were tuned to fly like their
  Gazebo counterparts (`copter-iris-sitl.md`, "Trajectory Equivalence";
  `ardupilot-sitl.md`, `plane-zephyr`). Altitude and track agree to
  centimetres, but speed and timing drift: a copter AUTO mission ends about
  3 s apart over about 95 s. At plot scale the two datasets look the same.
  Value by value they are not.

So compare runs within one physics. To compare NoVis/QGC with Gazebo, compare
statistics (durations, separations, errors), not values. The manifest says
which physics produced a dataset: `visualizer`, the vehicles' `model`, and
`clock.visualizer` for Gazebo.

## Gazebo

Seeded runs work with the Gazebo visualizer. The data is reproducible, but
it is not the same as ArduPilot-physics data for the same seed (see "Same
seed, different visualizers" above).

**Gazebo needs no clock participant of its own.** In Gazebo mode SITL takes
its time from Gazebo: `SIM_Gazebo::recv_fdm` advances by the FDM packet's
world time. Gazebo in turn waits for SITL: the `ArduPilotPlugin` blocks each
physics step until that vehicle's servo packet arrives. So the conductor gates
SITL (`--clock-gate`), and SITL gates the world. A SITL waiting at its gate
sends no servos, and the world stops. The wall clock leaked into that chain
in five places, each now closed:

1. **The plugin's lockstep was soft.** It waited only 1 ms for a SITL that had
   not yet connected, so the world free-ran at startup. Once connected, it
   waited 1 s, then reused the old command. Seeded runs set
   `<lockstep>1</lockstep>` on each vehicle's plugin (`Gazebo` rewrites the
   model SDF). The plugin then waits indefinitely, from the first step.
2. **Saved worlds start at their own `<sim_time>`** (`runway.world`:
   122970.888 s). A gated SITL took that as its first time step, so it was far
   past the conductor's first grant and the run stalled at the first ADVANCE.
   Under the gate, SITL now takes its first FDM timestamp as time 0. Every SITL
   sees the same one, because the world is held until each one has sent.
3. **`GAZEBO_TIMEOUT_US` reset.** After a 100 ms wait for FDM, `recv_fdm` compared
   wall time with `last_wall_time_us`. That value is never refreshed under the
   gate, so 5 s in, a wait reset `last_timestamp` and SITL time jumped. The
   reset is now skipped under the gate.
4. **Duplicate servo packets.** `recv_fdm` resends after each 100 ms without a
   reply. Under the gate, servo packets carry a `frame_count` (68 bytes, not
   64). The plugin drops anything not newer than what it has applied.
5. **The IMU lagged physics by a random 0–2 steps.** Gazebo 11's `ImuSensor`
   computes from `LinkData` messages that arrive on a transport thread
   (`ImuSensor::OnLinkData`). This holds even with `gzserver --lockstep` and
   even if the sensor is forced to update. Per-step dumps showed it: position,
   velocity and attitude were bit-identical for ~45 s, while the IMU differed
   from step 1. Under lockstep the plugin computes the same quantities itself,
   in the physics step, from the IMU's parent link (`UpdateLockstepImu`):
   - gyro = the link's world angular velocity, in the IMU frame;
   - accel = Δv/dt of the IMU point, minus gravity, in the IMU frame.

   This matches Gazebo's sensor to ~1e-15 m/s² once its lag is aligned. Free
   runs keep Gazebo's sensor.

**A vehicle that leaves the run releases the world.** When a SIMULATOR
participant departs (its GCS or Logic evicts it), the conductor sends it STOP
(`stop_departed_simulators`, set because `Gazebo.shares_physics`).
A gated Gazebo SITL then sends its plugin one packet with
`frame_count = 0xFFFFFFFF`. From that step on, the plugin stops waiting for that
SITL and holds its motors at zero. Without this, one finished vehicle froze
the shared world and the run stalled. The world is held until the release
arrives, so it takes effect at a fixed step.

Gazebo also runs with `--lockstep --seed <derive_seed(seed, 3)>`. Worlds with
a positive `real_time_update_rate` are set to 0, so the conductor's `speedup`
paces the run. The manifest's `clock.visualizer` records the Gazebo seed, the
physics step and the `ardupilot_gazebo` revision.

- **The plugin must be rebuilt and installed** (`cd ardupilot_gazebo/build &&
  make && sudo make install`). Gazebo loads the copy in
  `/usr/lib/x86_64-linux-gnu/gazebo-11/plugins`. A seeded Gazebo run refuses
  to start if that copy has no strict lockstep, since an old plugin ignores
  `<lockstep>` and the data would only look reproducible.
- **The Gazebo GUI is view-only** in a seeded run. Pausing or resetting the
  world from it breaks the run.

> **Confidence:** Confirmed by repeated runs, 2026-12-06 (see "How
> reproducibility was verified"). A free (`seed=None`) Gazebo run with the
> new plugin completed as before.

## Fork patches this relies on (ArduPilot submodule)

All are SITL-only and inactive without their flag:

- `--clock-gate` (`SIM_ClockGate`, waits in `Aircraft::time_advance`);
- `--seed N` (`AP_Math` noise seed);
- `--active-serial N` (`SIM_ActiveSerials`, see `ardupilot-sitl.md`);
- the logger arming fix (below);
- `SIM_Gazebo` under the gate: the servo `frame_count`, time 0 at the first
  FDM, no `GAZEBO_TIMEOUT_US` reset, and the release packet (see Gazebo above).

The `ardupilot_gazebo` submodule adds the plugin's strict-lockstep mode
(`<lockstep>`, off by default), including the plugin-side IMU.

A SITL binary built before these patches (stale build, or stock ArduPilot)
rejects the flags and exits at launch: rebuild from the submodule.

### Logger open at arming was a hidden wall-clock dependency

`AP_Logger_File::PrepForArming_start_logging` asks the IO thread to open the
log and busy-waits up to 1 s for it. Under the clock, that wait lasts as many
sim ms as the IO thread takes in wall time, so arming slipped by a random
10–30 ms. Disabling logging made two runs match, which pinned the cause. Under
an active gate, the patch opens the log synchronously instead.

## Channel noise has one seed: the Simulator's

The Oracle has no seed of its own. A seeded run derives the RSSI/Doppler noise
seed from `Simulator(seed=...)` (`_NOISE_SEED_KEY`) and draws each beacon
copy's noise from its own generator. A free run draws it from one unseeded
`self._rng`. An `Oracle(seed=...)` used to seed that shared generator, but
every vehicle's retransmit thread draws from it in a varying order, so the
noise never repeated between free runs. It was removed.

## Performance

A seeded run does about 324 steps/s, about 3.2× real time, measured with 2
copters. Each phase costs about 1 ms, of which about 0.4 ms per software phase
is fixed wake-up and message overhead. `speedup` above that changes nothing.
`clock_step_s=0.02` cuts run time by about 30%, but each hop then takes 20 ms.
Scaling to many vehicles (60) has not been tested.

## How reproducibility was verified

Run the same scenario twice. Hash every JSONL under `simulator/data/` with the
wall-clock keys stripped, and compare. Results:

- copters (AutoPlan + GuidedWaypointPlan, one GCS-owned) gave identical hashes
  across runs, under CPU load and at real-time pacing;
- seed 7 with QGC matched seed 7 with NoVis, for copter and plane;
- a different seed gave different data.

> **Confidence:** Confirmed by repeated runs, 2026-12-05.

With Gazebo (2026-12-06; run headless with `gzserver` to keep the test
unattended):
- two copters gave identical hashes for seed 7 at 1× and unpaced, and a
  different hash for seed 8;
- a Zephyr plane gave identical hashes for two seed-7 runs;
- the same seed-7 copter scenario gave a different hash with NoVis, as
  expected.

Comparing whole runs only says *whether* they differ. To find *where*, dump
every FDM packet the plugin sends (temporary debug code), then compare the
fields of two runs step by step. That is how the IMU lag was found: physics
matched for ~45 s while the IMU differed from step 1.

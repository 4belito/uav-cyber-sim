# Timing and Reproducibility (Seeded Runs)

`Simulator(seed=N)` makes a run reproducible: the same scenario and seed give
bit-identical data, whatever the machine load or wall pacing. `seed=None` (the
default) keeps the free-running mode, where every process runs on wall time,
exactly as before. Notebook `19-reproducibility_clock_gate.ipynb` demonstrates
it.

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
2. **DRAIN**: every software process (Logic, GCS, ADS-B injector, Oracle)
   reads all pending input and sends nothing.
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
  `ORC_DONE` is not used in seeded runs.
- **Seeds.** Every random stream gets `derive_seed(master, key, ...)`, which
  covers each SITL's `--seed` and the Oracle radio noise. The Oracle draws one
  generator per received beacon copy, keyed by (tx, rx, beacon time), so the
  noise never depends on the order it handles beacons in.
- **`--seed 0` reproduces an unseeded SITL; `--seed 1` does not.** glibc treats
  `srandom(0)` as `srandom(1)`.

## What a seeded run changes

- **ADS-B into SITL goes over TCP, not socat.** The injector listens on
  `VehPort.ADSB_SERIAL5`, and SITL's SERIAL5 is a `tcpclient` to it. socat
  can't join the clock, and it deadlocked startup: SITL opens SERIAL5 only
  after the clock starts, while the clock waited for the injector, which
  waited for socat.
- **Logic, the GCS and the injector are single stepped loops**, not forwarding
  threads.
- **GPS date and time are fixed.** SITL takes them from the wall clock at
  launch, which showed up as a `SYSTEM_TIME` difference between same-seed plane
  runs. Seeded runs pass `--start-time` for `SEEDED_START_TIME` (2026-01-01
  UTC). `Simulator(start_time=datetime(..., tzinfo=UTC))` overrides it, also in
  free runs. A datetime without a timezone is rejected, since it would mean a
  different instant on each machine.
- **QGC is view-only.** See `mavlink-routing.md`, "QGC view-only relay".
- **The run manifest records it.** `simulator/data/manifest.json` gets a
  `clock` section with `seed`, `step_s`, `start_time` (ISO 8601) and the ArduPilot
  revision.

## Not supported yet (rejected by `_check_seeded_scenario`)

These raise `NotImplementedError` rather than produce data that only looks
reproducible:

- the Gazebo visualizer, because Gazebo steps physics on its own clock and
  would need a world plugin gated like `--clock-gate`;
- MITM proxies, whose forwarder, sniffer and pursuit threads aren't stepped
  yet (`vehicle_pid` reserves a role for them);
- `GamePlan` and the `ObserverGame` controller;
- `Oracle(network_sim=True)`.

## Fork patches this relies on (ArduPilot submodule)

All are SITL-only and inactive without their flag:

- `--clock-gate` (`SIM_ClockGate`, waits in `Aircraft::time_advance`);
- `--seed N` (`AP_Math` noise seed);
- `--active-serial N` (`SIM_ActiveSerials`, see `ardupilot-sitl.md`);
- the logger arming fix (below).

`Simulator._require_fork_options` checks a seeded run's binary for the flags
and fails early on a stale build.

### Logger open at arming was a hidden wall-clock dependency

`AP_Logger_File::PrepForArming_start_logging` asks the IO thread to open the
log and busy-waits up to 1 s for it. Under the clock, that wait lasts as many
sim ms as the IO thread takes in wall time, so arming slipped by a random
10–30 ms. Disabling logging made two runs match, which pinned the cause. Under
an active gate, the patch opens the log synchronously instead.

## Free mode: the Oracle `seed` does not repeat the noise

Without a conductor, `Oracle._received_copy` draws RSSI/Doppler noise from one
`self._rng` shared by every vehicle's retransmit thread. The order in which
threads draw from it varies, so `Oracle(seed=...)` alone does not make the
noise repeat between free runs. Use `Simulator(seed=...)` for that.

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

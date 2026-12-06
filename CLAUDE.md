# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

UAV-CYBER-SIM is a modular, distributed multi-UAV simulation framework for coordination and cybersecurity research. It integrates ArduPilot SITL, Gazebo, QGroundControl, and PyMAVLink to enable realistic multi-drone mission execution, adversarial testing, and Remote ID spoofing experiments.

## Environment Setup

The project uses [uv](https://docs.astral.sh/uv/) for Python environment management (Python 3.11):

```bash
uv sync
source .venv/bin/activate  # or prefix commands with: uv run
```

Dev container is available in [.devcontainer/Dockerfile](.devcontainer/Dockerfile) with full ArduPilot/Gazebo toolchain pre-built.

A prebuilt image can also be run directly via the [Makefile](Makefile) (`make pull`, `make run`, or `make vnc-run` for a remote TurboVNC display) instead of building the dev container locally.

## Editing Workflow

- Prefer the VS Code edit tool that presents changes for review and lets the user keep or undo them. If it is unavailable, briefly notify the user that direct workspace edits will be used, then proceed and show the resulting diff. Do not repeatedly ask for permission to use this fallback.

## Running Simulations

```bash
# Headless (fastest, supports 60+ UAVs)
python run.py --visualizer novis

# With Gazebo 3D visualization (max ~3 UAVs)
python run.py --visualizer gazebo

# With QGroundControl (max ~25 UAVs)
python run.py --visualizer QGroundControl
```

Jupyter notebooks in the root are the primary way to run simulations, numbered by complexity/theme: `1-*`/`2-*` single-vehicle basics, `3-*` fleets, `4-*`/`5-*` GCS monitoring and intervention, `6-*` collision avoidance, `7-*` pursuit-evasion, `8-*` Remote ID spoofing, `9-*` through `16-*` MITM attacks (passthrough, blackout, fleet hijack, GCS spoofing, hijack-pursuit, stealth hijack, ghost-mission/naive data injection), `17-*` Remote ID spoofer localization (observer RSSI → GCS multilateration, replicating `rid_localization/`); `17-*_city` stages it in `small_city_demo.world` with a live Gazebo overlay of the observers' joint fix (`LocalizationOverlay`), `18-*` Doppler localization game (3 observers vs. a spoofer, 4 optimal/random policy cases, GCS UKF); `18-*_city` plays it in `small_city_demo.world` (`SCALE = 0.2`, drones starting inside the city square, 20 m floor, UKF from the first beacon) with the same live overlay. Seeded runs are introduced in `2-simple_sim_iris`.

### Reproducible (seeded) runs

`Simulator(seed=N)` runs every process in lockstep on one conductor clock (`simulator/clock/`, `SimPort.ORC_CLOCK`). The same scenario and seed give bit-identical data. `seed=None` (default) is the free, wall-clock mode, unchanged.

- **Options.** `clock_step_s` (default 0.01) is the step length and the cost of one hop between processes. `start_time` (a timezone-aware `datetime`) sets the GPS date (default `SEEDED_START_TIME`, 2026-01-01 UTC, when seeded).
- **Firmware.** Needs the ArduPilot fork flags `--clock-gate`, `--seed` and `--active-serial`.
- **Gazebo.** Supported: SITL's gate also holds the world through the `ArduPilotPlugin`'s strict lockstep (`<lockstep>1</lockstep>`, set at runtime), and the plugin computes the IMU itself. Needs the rebuilt plugin installed (`cd ardupilot_gazebo/build && make && sudo make install`). Data is reproducible, but not the same as ArduPilot-physics data.
- **Same seed across visualizers.** NoVis and QGC give bit-identical data (QGC only watches). Gazebo flies the vehicles with its own physics (`gazebo-iris`/`gazebo-zephyr` vs `copter-iris`/`plane-zephyr`), so its data is reproducible but a different dataset; plots look alike because the headless models were tuned to match.
- **Not supported yet:** MITM, the Doppler game, `network_sim`.

Details are in [`timing-and-reproducibility.md`](docs/context/timing-and-reproducibility.md).

## Linting and Type Checking

```bash
ruff check .
ruff format .
mypy simulator/
```

Config in [pyproject.toml](pyproject.toml): line-length 88, targets py311, `ignore_missing_imports=true`.

### Strict Type Checking Requirements

Pylance runs in **strict mode** (`python.analysis.typeCheckingMode: strict` in [.vscode/settings.json](.vscode/settings.json)). All code must satisfy strict type checking. Follow these rules in every change:

- **Annotate all function signatures** — every parameter and return type must be explicitly typed. No bare `def f(x)` or missing `-> ReturnType`.
- **No implicit `Any`** — avoid `Any` unless interfacing with an untyped third-party library (e.g. `pymavlink`). When you must use `Any`, narrow it as soon as possible with a cast or isinstance check.
- **Use precise container types** — prefer `list[int]` over `List[int]`, `dict[str, float]` over `Dict`, `tuple[int, ...]` over `Tuple`. Use `Sequence`, `Mapping`, or `Iterable` for read-only parameters.
- **Narrow `Optional` / `X | None`** — always guard with `if x is not None` before use; never assume a value is present.
- **Dataclasses and TypedDicts** — use `@dataclass` or `TypedDict` for structured data instead of untyped `dict` literals.
- **Treat warnings as errors** — `reportMissingParameterType`, `reportMissingReturnType`, `reportMissingTypeArgument`, `reportUnknownParameterType`, and `reportUnknownVariableType` are all active warnings; do not introduce new instances of these.
- **Run `mypy simulator/` before finishing** — confirm zero new errors before considering a task done.

## Architecture

### Process Model

Each simulated vehicle spawns multiple OS processes, launched in order MITM -> ADS-B -> Logic -> SITL:

- **MITM proxy** (`simulator/mitm.py`, optional): Interposed on the vehicle's GCS<->Logic MAVLink links when the vehicle config enables it; a `MITMStrategy` can inspect, modify, or drop messages
- **SITL**: ArduPilot software-in-the-loop firmware (TCP port `5760 + offset`)
- **Logic** (`simulator/logic.py`): Bidirectional MAVLink proxy; executes the vehicle's mission plan
- **ADS-B Injector** (`simulator/adsb_injector.py`): Injects nearby traffic into ArduPilot
- **GCS** (`simulator/gcs.py`): Monitors telemetry for a group of vehicles

A single **Oracle** (`simulator/oracle.py`) coordinates all vehicles over ZMQ — PUB/SUB for collecting positions and distributing Remote ID beacons, ROUTER/DEALER for detecting mission completion.

### Communication Stack

```text
ArduPilot SITL <--TCP--> Logic <--UDP--> [MITM proxy, optional] <--UDP--> GCS
                                |
                              ZMQ PUB/SUB --> Oracle --> ZMQ ROUTER/DEALER
```

Port allocation is managed in [simulator/config.py](simulator/config.py) with per-vehicle offsets:

- ARP_SERIAL0: `5760 + offset` (plus `ARP_SERIAL1`/`ARP_SERIAL2` at `5762`/`5763` for SITL's SERIAL1/SERIAL2; the QGC relay reads `ARP_SERIAL1`)
- LOGIC_ADSB: `5761 + offset`
- LOGIC_RID/ORC_RID: `5764`/`5765 + offset`
- LOGIC_CMD: `5766 + offset`
- MITM_TELEM/MITM_CMD: `5767`/`5768 + offset` (only used when the MITM proxy is enabled for that vehicle)
- ADSB_SERIAL5: `5769 + offset` (ADS-B injector listens, SITL SERIAL5 connects over TCP)
- SimPort: `QGC_TELEM` 14550, `ORC_DONE` 14560, `ORC_CLOCK` 14561 (seeded runs only)

### Port Naming Rule

Every port constant in [simulator/config.py](simulator/config.py) (`VehPort`, `SimPort`, `GCS_TELEM_WINDOW`) is named `<OWNER>_<CONTENT>`. Follow this rule whenever you add or rename a port:

- **`OWNER` is the process that opens (binds) the port**, not the process that connects to it. Use only these tokens: `ARP` (ArduPilot SITL), `LOGIC`, `ORC` (Oracle), `GCS`, `MITM`, `QGC`, `ADSB` (ADS-B injector). Add a new token only for a new process.
- **`CONTENT` is what the port carries**: `CMD`, `TELEM`, `RID`, `ADSB`, `DONE`, `SERIAL<n>`. Do not put a direction (`UP`, `DOWN`, `IN`, `OUT`) or the name of the connecting process in the name.
- **To find the owner, look at who binds.** For UDP and TCP that is the listener (`LOGIC_CMD`: Logic listens, the GCS or MITM sends). For ZeroMQ, `PUB` and `ROUTER` bind and `SUB` and `DEALER` connect (see `simulator/helpers/connections/zeromq.py`), so on a publish port the owner is the sender (`LOGIC_RID`: Logic publishes, the Oracle subscribes).
- **A range of ports ends in `_WINDOW`** (`GCS_TELEM_WINDOW + k + offset`, one port per GCS watching the vehicle).
- **`SitlPort` is the exception**: those ports are opened by ArduPilot itself and keep ArduPilot's own names (`SIM_OUT`, `SIM_IN`, `RCIN`, ...). Do not rename them.
- **One name per port.** When renaming, update every use in the repo (code, comments, `docs/context/`, notebooks, slides) and leave no alias behind.
- **Code goes first.** Docs, diagrams and the slides in `docs/*.pptx` label links with the exact constant name from `config.py`. Never invent a descriptive label for a link. The one shorthand allowed on slides is `GCS_TELEM`, and only with a note defining it as `GCS_TELEM_WINDOW + k`.

### Key Classes

| Class | File | Role |
| :--- | :--- | :--- |
| `Simulator` | `simulator/sim.py` | Orchestrates all processes; call `.launch()` |
| `Oracle` | `simulator/oracle.py` | Global coordinator; call `.run()` to execute missions |
| `SimVehicle` | `simulator/entities/simvehicle.py` | Vehicle definition with plan |
| `SimGCS` | `simulator/entities/simgcs.py` | GCS entity; explicit vehicle ownership via `.own()` (launches/controls) vs `.monitor()` (watches only); controllers (interventions, RID localization, observer game) via `.add()` (`simulator/control/`) |
| `GCS` | `simulator/gcs.py` | Ground control station process: telemetry monitoring |
| `Logic` | `simulator/logic.py` | Per-vehicle MAVLink proxy + plan executor |

### Mission Planning

Plans live in [simulator/planner/plans/](simulator/planner/plans/):

- `AutoPlan` — waypoints uploaded as a mission, flown by the autopilot (AUTO mode)
- `GuidedWaypointPlan` — waypoints sent one by one by Logic, the next once the previous is reached (GUIDED); optional `fly_not_before_s` for a synchronized start
- `TrajectoryPlan` — a continuous path `p(t)` tied to time (`CircularTrajectory`, `LinearTrajectory`), sampled every `update_interval` and sent with a velocity feed-forward; vehicles started together keep fixed relative timing
- `PursuitPlan` — target not known in advance: re-read at runtime from another vehicle's Remote ID
- `GamePlan` — one side of the Doppler localization game (`simulator/localization/game/`): the spoofer re-plans its own policy (iLQ or random) in a worker process; observers hold while their GCS steers them (`ObserverGameController`)
- `InterventionPlan` — a GCS takes over an already-flying vehicle (no arm/takeoff), then holds, lands, or resumes the original mission

Plans are composed of `Action` sequences (arm, takeoff, upload_mission, start_mission, land, etc.) defined in [simulator/planner/actions/](simulator/planner/actions/).

Timing lives on `Action`: optional `not_before_s` (sim seconds after launch, `sim_elapsed_s`) holds an action until then, keeping the position stream (Remote ID) on. A `Plan` is an `Action`, so its own `not_before_s` keeps the vehicle on the ground, disarmed, before the whole plan; plan constructors take it as `plan_not_before_s` (start vehicles at different times; every plan but `InterventionPlan`). A gate reached more than `LATE_TOLERANCE_S` past its time logs a "begins late" warning. Plans with a main FLY action (`GuidedWaypointPlan`, `TrajectoryPlan`, `GamePlan`, and the GCS-side `ObserverGame`) also take `fly_not_before_s`: fly to the first point, hover, and set off together at that time.

### Coordinate Systems

Two coordinate representations (see [simulator/helpers/coordinates.py](simulator/helpers/coordinates.py)):

- `ENUPose` — East-North-Up local frame (meters from origin)
- `GRAPose` — Geodetic (lat°, lon°, alt m)

### Visualizers

Abstract `Visualizer` base in [simulator/visualizer/visualizer.py](simulator/visualizer/visualizer.py), with three backends in [simulator/visualizer/](simulator/visualizer/): `gazebo/`, `QGroundControl/`, `novisualizer/`. QGC is view-only in every run: a one-way relay (`QGroundControl/relay.py`) carries each SITL's SERIAL1 (`ARP_SERIAL1`) to QGC and drops whatever QGC sends. The QGC binary (`QGroundControl/QGroundControl.AppImage`) is v4.4.0 rebuilt without its "New Version Available" and "Connected to Vehicle N" dialogs: the `qgc-v4.4.0-uav` GitHub release, built by `tools/qgc/build_qgc_appimage.sh`. Gazebo models and worlds are generated at runtime into `runtime_models/` and `runtime_worlds/`.

## Submodules

- `ardupilot/` — ArduPilot firmware (built with `waf --board sitl`)
- `ardupilot_gazebo/` — Gazebo plugin bridging SITL to physics engine

After cloning: `git submodule update --init --recursive`

## Extended Context

Detailed architecture notes, confirmed behaviors, known bugs and fixes live in [`docs/context/`](docs/context/):

- [`mavlink-routing.md`](docs/context/mavlink-routing.md) — port map (incl. `ADSB_SERIAL5` and seeded-only `ORC_CLOCK`, QGC relay on `ARP_SERIAL1`), QGC connection model, QGC view-only relay (mission from file, parameter snapshot, why QGC needs both), ArduPilot MissionItemProtocol behavior
- [`mission-planning.md`](docs/context/mission-planning.md) — AutoPlan order, upload protocol (MISSION_COUNT resend, non-blocking steps); GuidedWaypointPlan ArduPlane (PlaneTakeOff/PlaneGoTo/PlaneLand, AUTOLAND_DIR_OFF, origin_heading threading)
- [`ardupilot-sitl.md`](docs/context/ardupilot-sitl.md) — parm files, Gazebo Zephyr axis alignment, TECS/L1 tuning, plane-zephyr SITL physics model, frame-string routing, JSON model ROMFS gotcha, AUTOLAND parameters (WP_DIST/WP_ALT/DIR_OFF), fork flags (`--clock-gate`/`--seed`/`--active-serial`), active-channel rule, copter stream defaults off SERIAL0 and `MAVn_` numbering, wall-clock GPS date
- [`copter-iris-sitl.md`](docs/context/copter-iris-sitl.md) — copter-iris frame: iris.json physics, copter-iris.parm, ROMFS auto-rebuild, trajectory equivalence vs gazebo-iris
- [`gazebo-models.md`](docs/context/gazebo-models.md) — color template system (Jinja2), OGRE material scripts, physics/ardupilot/color_template layout, URI replacement pitfall
- [`mitm-attacks.md`](docs/context/mitm-attacks.md) — MITM attack taxonomy: strategy classes (passthrough/blackout/intervention/hijack-pursuit/spoof-gcs/cloak-position/ghost-mission), StealthModeMask, and attack-family → notebook map
- [`rid-localization.md`](docs/context/rid-localization.md) — spoofer localization: Oracle radio channel (RIDFrame, rssi_dbm/doppler_hz), observer RID_RX reports, GCS RIDLocalizer with pluggable estimators (RSSI multilateration, Doppler UKF), TrajectoryPlan, the Doppler game (GamePlan, ObserverGameController, worker-process planning), broadcast-position range quirk, scoring window, SCALE caveat for Doppler
- [`timing-and-reproducibility.md`](docs/context/timing-and-reproducibility.md) — seeded runs: conductor clock (ADVANCE/DRAIN/ACT, one step per hop), seed derivation, departures, ZMQ epoch marks, fixed GPS start time, logger arming fix, Gazebo (transitive gating through plugin lockstep, world `<sim_time>` origin, release on departure, plugin-side IMU), same seed across visualizers (NoVis = QGC ≠ Gazebo), unsupported scenarios, free-mode Oracle noise caveat, speed, how reproducibility is verified
- [`known-issues.md`](docs/context/known-issues.md) — open, experimentally reproduced issues only (fixed ones are removed; their lessons live in the topical files)

When a session uncovers something non-obvious worth preserving here — a bug's root cause, a subtle hardware/firmware/simulator behavior, a workaround for a specific issue — proactively ask the user for permission to add or update the relevant `docs/context/*.md` file before ending the task. Don't update these files silently or without being asked.

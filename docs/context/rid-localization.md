# Remote ID Spoofer Localization (RSSI and Doppler)

How cybersim locates a Remote ID transmitter from the physical signal it sends,
not from what its beacon claims. Two notebooks replay `rid_localization/`
scenarios with real SITL copters:

- `17-rid_spoofer_localization.ipynb`: RSSI, `configs/rssi_localization_4obs.yaml`;
- `17-rid_spoofer_localization_city.ipynb`: the same RSSI method in the city
  world, with the live Gazebo localization overlay;
- `18-rid_spoofer_doppler_game_4_cases.ipynb`: headless Doppler runs for all four cases;
- `18-rid_spoofer_doppler_game_dev.ipynb`: a faster, single-case loop for developing the game and UKF, with selectable visualization.
  (`scripts/differential_game/run_closed_loop_ukf_suite.py`); see "Doppler game"
  below. `rid_localization/` is a git subtree of the separate
`Abenezergirma/remote_id_localization` repo. It is kept independent, with its
own `.venv`, and cybersim does not import it: the few algorithms used here are
ported into `simulator/`.

## Data flow

```text
spoofer Logic --RIDFrame(beacon=possibly fake, true_enu_pos, true_enu_vel)--> Oracle
  Oracle (channel): keeps true state private; builds per-observer
                    RIDReception(beacon, rssi_dbm, doppler_hz)
observer Logic (report_rid_rx=True): RIDManager on_reception
  -> RID_RECEPTION (MAVLink 2, message ID 42010):
     beacon_time_usec, transmitter_sysid, rssi_dbm, doppler_hz
     observer sysid is the MAVLink source system ID
GCS (SimGCS.add(RSSILocalization|DopplerLocalization)): LocalizationController -> RIDLocalizer(estimator)
  groups reports by (tx sysid, beacon time); once estimator.min_observers have
  one beacon, the estimator solves it:
    "rssi":    RSSIMultilateration (range_m + multilaterate, >= 4 observers)
    "doppler": DopplerUKF (per-transmitter UKF, >= 3 observers)
  -> data/rid_estimates_<gcs>.jsonl (SimGCS.rid_estimates())
```

`RIDData` contains only the broadcast fields, which may be spoofed. The
sender-to-Oracle `RIDFrame` carries that beacon separately from simulator truth.
The Oracle uses truth to compute receiver-specific channel measurements, then
relays an `RIDReception` containing the beacon and those measurements—never the
true positions or velocities. Observer and GCS code therefore cannot access the
Oracle's ground truth through a reception.

## Where the code lives

| Piece | File | Role |
|---|---|---|
| Radio model | `simulator/entities/radio.py` | `RadioModel`: log-distance path loss (`rssi_dbm`) and its inverse (`range_m`), and one-way Doppler (`doppler_hz`, noise `doppler_noise_std_hz`). Ports of `propagation/log_distance.py`, `localization/rssi_range.py`, `sensors/doppler.py`. |
| Beacon | `simulator/entities/riddata.py` | `RIDData` contains only spoofable broadcast claims. |
| Uplink frame | `simulator/entities/riddata.py` | `RIDFrame(beacon, true_enu_pos, true_enu_vel)` is sent Logic → Oracle only; truth is not relayed. |
| Reception | `simulator/entities/riddata.py` | `RIDReception(beacon, rssi_dbm, doppler_hz)` keeps receiver-side measurements separate from the beacon. |
| Channel | `simulator/oracle.py` | `Oracle(radio=...)` (noise seeded by `Simulator(seed=...)`); `_received_copy` adds the RSSI and Doppler each receiver measures. |
| MAVLink report | `simulator/helpers/connections/mavlink/customtypes/rid_reception.xml`, `rid_reception.py` | Defines and registers `RID_RECEPTION` (private message ID 42010); project connections use MAVLink 2 so the extended message ID can be decoded. |
| Observer reporting | `simulator/runtime/vehicle/mav_manager.py` | `MAVLinkManager.report_rid_rx`, passed by `VehicleRuntime` as `RIDManager(on_reception=...)`, runs on the RID receive thread and forwards each `RIDReception` to GCS telemetry links. |
| Config | `simulator/localization/config.py` | `RSSILocalization(radio, min_observers, range_std_m)` / `DopplerLocalization(radio, ukf, start_on_demand)` — GCS controller specs (`simulator.control.ControllerSpec`, added with `SimGCS.add`, at most one per GCS); each holds only its method's options and builds its estimator (`make_estimator`). |
| Localizer | `simulator/localization/localizer.py`, `estimate.py`, `rssi.py`, `metrics.py` | `RIDLocalizer(estimator)` (grouping, expiry, JSONL); `Reception`, `BeaconEstimator` protocol, `RIDEstimate` (scalar `std_m` and optional position covariance; `read_rid_estimates`); `RSSIMultilateration` (+ `multilaterate`, port of `RangeMultilateration`); `localization_metrics`. All re-exported from `simulator.localization`. |
| Doppler UKF | `simulator/localization/doppler.py` | `DopplerUKF` (a `BeaconEstimator`, one filter per transmitter; `latest()`, `start()`), `UKFSettings`. Port of `differential_game/ukf_doppler.py` (matches to ~1e-9). |
| GCS hook | `simulator/localization/controller.py` | `LocalizationController.feed`: routes `GLOBAL_POSITION_INT` + `RID_RECEPTION` from every monitored vehicle. |
| Flight paths | `simulator/planner/trajectories.py`, `planner/plans/trajectory.py` | `CircularTrajectory` / `LinearTrajectory` (same parameters as the YAML `trajectory` blocks). `TrajectoryPlan`: fly to the start point, then `make_follow_trajectory(..., not_before_s=fly_not_before_s)`, which hovers there until that time. The hold is the FLY action's `not_before_s` (`Action`); `GuidedWaypointPlan(fly_not_before_s=...)` and `GamePlan` use it the same way. |
| Path following | `simulator/planner/actions/navigation.py` | `FollowTrajectory`: sends `p(t)` plus a velocity feed-forward. It subclasses `PeriodicTargetStep`, the shared loop that re-sends a moving target; `PursueStep` (pursuit plan) uses the same base. |
| Timed truth | `simulator/helpers/logging/log_reader.py` | `read_true_track_timed`: true track plus boot time, on the same clock as `RIDEstimate.t`. |

## Gazebo localization visualization

`Gazebo(show_localization=True)` enables automatic overlays during
`Simulator.run()` for every GCS with a `LocalizationSpec`. Each overlay follows
all transmitter sysids that GCS estimates and draws observer-colored dashed
rays from its `report_rid_rx` vehicles. `show_localization=False` disables the
overlays; `show_localization_ranges=True` additionally draws the observer range
spheres.

Each estimate includes an optional `position_covariance_m2` in its JSONL record.
RSSI multilateration approximates it from the local observer geometry, RSSI
noise, and `RSSILocalization.range_std_m` (additional range error such as stale
observer telemetry). The Doppler UKF supplies its position block from the filter
covariance. The overlay renders a 95% 3-D covariance ellipsoid using the
$\\chi^2_{3,0.95}$ scale, rather than reducing directional uncertainty to a
sphere. `std_m = \\sqrt{\\operatorname{tr}(P)}` remains for summaries and older
consumers; estimates without covariance use the legacy isotropic fallback.

## Behaviors worth knowing

- **Who hears a beacon uses broadcast positions, not true ones.** The Oracle's
  range check (`transmission_range`, default 100 m) compares the sender's
  *broadcast*, possibly fake, position with the receiver's. A spoofer claiming a
  far-away position is not heard unless the range covers that position. The
  notebook uses `transmission_range=1000`. This is existing behavior; only RSSI
  uses true positions.
- **Beacon send time identifies a transmission.** Each observer reports
  `rid.last_update` (the sender's boot clock), so the GCS can group the reports
  of one beacon exactly. A beacon that never gathers enough reports (heard by
  too few observers, or a late report of an already-solved one) is dropped once
  its transmitter's beacons are 2 s newer (beacon time, not wall clock).
- **Observer position error is the main remaining v1 error.** The GCS pairs each
  RSSI with the observer's *latest* `GLOBAL_POSITION_INT`, not its position when
  the beacon was sent. At 10 m/s this gives about 1–2 m of error, mostly
  vertical (first headless run: 3-D RMSE 2.5 m, horizontal 0.66 m, 290 of 300
  beacons solved).
- **Poor geometry before the scenario starts.** Estimates are produced for the
  whole run. While the observers are on the ground or climbing, they are all at
  nearly the same height, so the vertical solution is ill-conditioned (errors of
  up to about 230 m). Score only `[START_T, START_T + DURATION]`, as
  `rid_localization` does.
- **`SCALE` in notebook 17.** `Trajectory.scaled(f)` multiplies positions *and*
  speeds by `f`, with time unchanged, so the scenario keeps its shape, phases and
  duration. `SCALE = 1` is the localization repo's geometry and is too large to
  see in Gazebo; the default is 0.1. With the ideal radio, every RSSI shifts by
  `20·log10(f)` dB, so localization is unaffected. Keep `f` above ~0.05 so no
  range drops below `d0 = 1 m`. `START_T` is derived from the highest start
  altitude.
- **At least 4 observers.** Linearized 3-D multilateration needs 4. With 3,
  `multilaterate` returns `None`, which is why the 3-observer `baseline.yaml`
  cannot be localized.
- **Under Gazebo the vehicle clock does not start at 0.** SITL takes
  `time_boot_ms` from Gazebo's simulation time, which can be huge: about
  123,000 s was seen in one run, the same for every vehicle. Use
  `VehicleState.sim_time_s` only for durations. Launch-relative times
  (`not_before_s`, `WaitUntil`) use `sim_elapsed_s`, which counts from the first
  clock-carrying message (`VehicleState.sim_epoch_s`). `MAVLinkManager` logs
  that epoch once as a `sim_epoch` record, and analysis reads it back with
  `log_reader.read_sim_epoch`. Before this
  fix, an absolute `WaitUntil(83)` passed instantly under Gazebo, the vehicles
  started unsynchronized, the scoring window was empty, and the error plot's
  x-axis spanned 0 to 123,000 s. Measured epoch spread: about 0.1 s under
  Gazebo (shared clock) and a few seconds headless (separate SITL boots).
  `START_T` must leave time to arm and climb (WPNAV climb is about 2.5 m/s).
- **Keep `GLOBAL_POSITION_INT` streaming.** It drives Remote ID broadcasting.
  `GoTo(stop_asking_pos=True)` stops it, so `TrajectoryPlan` passes
  `stop_asking_pos=False`, and `WaitUntil` / `FollowTrajectory` request it again.
- **Subprocesses use the `python` on PATH.** Run notebooks and scripts with
  `.venv` active. Otherwise the GCS/Logic processes may start under conda's base
  Python (no matplotlib) and every vehicle times out.

## Not yet implemented

Pairing RSSI with the observer's position at beacon time; RSSI noise/bias
experiments (`RadioModel.noise_std_db` + `Simulator(seed=...)` already exist);
spoof detection by comparing the claimed position with the estimate; a solver
for 3 observers; AoA sensors.

## Doppler game (notebook 18)

Replicates `run_closed_loop_ukf_suite.py`: 3 observers + 1 spoofer, re-planning
every 2 s over an 8 s horizon. Each side is optimal (iLQ best response on the
Doppler Fisher information, `-logdet(J) + γ‖u‖²`) or random (`0.6·N(0, I)`
acceleration held 2 s), giving 4 cases (`Case`). The model, solver and planners
in `simulator/localization/game/` are numpy ports generalized to N observers; the iLQ solver
is bit-identical to the reference.

| Piece | File | Role |
|---|---|---|
| Game model | `simulator/localization/game/model.py` | `GameParameters`, point-mass `step`/`rollout`, `fim`, `stage_cost`, `joint_state`. |
| iLQ solver | `simulator/localization/game/ilq.py` | `observer_best_response`, `spoofer_best_response`, `zero_sum`. |
| Policies | `simulator/localization/game/policy.py` | `Case`, `GameSettings` (incl. `scale`), `Planner`, `PlannedPath`. |
| Live re-planning | `simulator/localization/game/player.py` | `GamePlayer` thread + **worker process**, `PathHolder`, `gpi_state`. |
| Path following | `simulator/planner/actions/navigation.py` | `FollowPlan(PeriodicTargetStep)`: setpoints from the latest plan. |
| Spoofer side | `simulator/planner/plans/game.py` | `GamePlan(side="spoofer")`: `PlaySpoofer` plans from its own state and the observers' RID (`bind_rid_getter`). |
| Observer side | `simulator/runtime/gcs_game.py`, `simulator/localization/game/observer.py` | `GamePlan(side="observers")` holds; the GCS's `ObserverGameController` (built from an `ObserverGame` controller spec, added after a `DopplerLocalization(start_on_demand=True)`) plans from that UKF, starts it at the game start, and commands the observers through `VehicleCommander`s (shared with `InterventionRunner`). |

Behaviors worth knowing:

- **Information model is decentralized** (the suite is one central loop): the
  GCS plans observers from its UKF estimate; the spoofer plans from its true
  state and the observers' RID; a best response assumes the opponent keeps
  constant velocity; in `zero_sum` each side solves the joint game itself.
- **Planning runs in a worker process.** One iLQ solve is ~1.2 s of CPU. On a
  thread it held the GIL ~60% of the time: the GCS dropped ~35% of RID_RX
  reports (UDP overflow) and the spoofer's Logic published ~60% of its beacons.
  With `multiprocessing` ("spawn") the host never stalls.
- **The UKF starts when the game starts** (`DopplerUKF(active=False)` +
  `start()` from the controller), as in the suite. Started at the first beacon
  on the ground, it ran ~75 s with all Doppler shifts ≈ 0 (position
  unobservable), drifted ~100 m and became overconfident.
- **Real copters need `UKFSettings.velocity_std_mps` (~0.15 m/s).** The Doppler
  the Oracle computes and the one implied by GCS telemetry differ (sampling
  times, jitter): median ~1.3 Hz, p90 ~5 Hz during the game. The suite assumes
  perfect knowledge (0).
- **`SCALE` works for planning but costs Doppler accuracy.** `GameSettings.scale`
  makes planners solve in full-scale units (exact; the solver has absolute
  constants), but copter velocity jitter does not scale, so Doppler SNR drops
  ~1/SCALE. One zero-sum run: ~4 m final error at `SCALE = 1`, ~25 m at 0.1. Use
  `SCALE = 1` for results.
- **The closed loop is chaotic:** a 1e-9 perturbation changes the optimal cases
  by several metres (offline check), so compare cases over several runs.
- **Re-broadcast beacons:** a beacon is re-sent unchanged when no new fix came
  in; `read_sent_beacon_times` returns distinct send times.

### Comparing Gazebo and NoVis game runs

`tools/compare_game_runs.py` compares two archived `simulator/data/` folders
without changing or rerunning the scenario. It reports actual-track differences
at matching launch-relative times, each run's planned-versus-flown game-path
error, and the spoofer's UKF error against truth when estimate logs are present.
The output includes manifest mismatch warnings so comparisons with changed
scenario settings are visible.

Each `Simulator.launch()` clears the active `simulator/data/` outputs. Archive
each run to a fresh directory before launching the other backend, then compare:

```bash
mkdir -p /tmp/doppler-runs
# Run the scenario with Gazebo, then archive its outputs.
cp -a simulator/data /tmp/doppler-runs/gazebo
# Run the same scenario with NoVis, then archive its outputs.
cp -a simulator/data /tmp/doppler-runs/novis
uv run python -m tools.compare_game_runs \
  /tmp/doppler-runs/gazebo /tmp/doppler-runs/novis \
  --json-output /tmp/doppler-runs/comparison.json
```

The two destination paths must be fresh when copied; the second run's archive
must not be nested inside the first. The comparison uses the per-vehicle
`sim_epoch` records, `msgs/`, `game_plans/`, and any `rid_estimates_*.jsonl`
files in each archive. Missing or unscorable game-plan/UKF data is shown as
unavailable, not treated as zero error. This measures the gap; it does not
alter either backend's physics or make their trajectories identical.

A paired seed-7 run of the city game (`SCALE = 0.2`, 60 s game) showed why
game-track differences should not be read as a direct aircraft-model error:

| sysid | Cross-backend track RMSE | p95 |
|---:|---:|---:|
| 1 | 53.27 m | 99.40 m |
| 2 | 34.08 m | 64.22 m |
| 3 | 11.86 m | 15.60 m |
| 4 | 14.07 m | 30.66 m |

Yet each backend followed its own latest plan closely: plan-tracking RMSE was
0.07–0.13 m in Gazebo and 0.08–0.11 m in NoVis. The spoofer UKF's 3-D RMSE
against truth was 8.65 m and 9.58 m, respectively. This is consistent with the
live game replanning from backend-specific states amplifying small differences;
it is not evidence that either autopilot fails to track its plan. For an
aircraft-physics check, compare a shared fixed route first (the Notebook 2 Iris
benchmark is recorded in `copter-iris-sitl.md`) before tuning model parameters.


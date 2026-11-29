# Remote ID Spoofer Localization (RSSI)

How cybersim locates a Remote ID transmitter from the physical signal it sends,
not from what its beacon claims. Notebook `17-rid_spoofer_localization.ipynb`
replays the `rid_localization/` scenario `configs/rssi_localization_4obs.yaml`
with real SITL copters. `rid_localization/` is a git subtree of the separate
`Abenezergirma/remote_id_localization` repo. It is kept independent, with its
own `.venv`, and cybersim does not import it: the few algorithms used here are
ported into `simulator/`.

## Data flow

```text
spoofer Logic --RIDFrame(rid=possibly fake RID, true_enu_pos)--> Oracle
  Oracle (channel): rssi = RadioModel.rssi_dbm(|true_tx - true_rx|)
                    -> relays RIDData with rssi_dbm set (true position stripped)
observer Logic (report_rid_rssi=True): RIDManager on_beacon -> report_rid_rssi
  -> DEBUG_VECT name="RID_RSSI", time_usec=beacon send time, x=rssi, y=tx sysid
GCS (SimGCS.localize_rid=RadioModel): RIDLocalizer
  groups reports by (tx sysid, beacon time); once 4 observers have one beacon:
  range = RadioModel.range_m(rssi), position = multilaterate(observers, ranges)
  -> data/rid_estimates_<gcs>.jsonl (SimGCS.rid_estimates())
```

RSSI is computed at the Oracle because it depends on the transmitter's
**true** position, and only the channel model may know that. Receivers get a
number, nothing more, so observer and GCS code cannot cheat.

## Where the code lives

| Piece | File | Role |
|---|---|---|
| Radio model | `simulator/entities/radio.py` | `RadioModel`: log-distance path loss (`rssi_dbm`) and its inverse (`range_m`). Port of `propagation/log_distance.py` + `localization/rssi_range.py`. |
| Uplink frame | `simulator/entities/riddata.py` | `RIDFrame(rid, true_enu_pos)` is sent Logic → Oracle only. `RIDData.rssi_dbm` is set only by the channel. |
| Channel | `simulator/oracle.py` | `Oracle(radio=..., seed=...)`; `_received_copy` adds the RSSI each receiver measures. |
| Observer reporting | `simulator/runtime/vehicle/rssi_reporter.py` | `report_rid_rssi`, passed by `logic.py` as `RIDManager(on_beacon=...)`, runs on the RID receive thread as each beacon arrives, sends via `MAVLinkManager.send_to_gcs` (locked against the telemetry forwarder). |
| Estimator | `simulator/runtime/rid_localizer.py` | `multilaterate` (port of `RangeMultilateration`), `RIDLocalizer`, `RIDEstimate`, `localization_metrics`. |
| GCS hook | `simulator/gcs.py` | `_feed_localizer`: routes `GLOBAL_POSITION_INT` + `DEBUG_VECT RID_RSSI`. |
| Flight paths | `simulator/planner/trajectories.py`, `planner/plans/trajectory.py` | `CircularTrajectory` / `LinearTrajectory` (same parameters as the YAML `trajectory` blocks). `TrajectoryPlan`: `Plan.start_at` (fly to the start point and hold until `start_time_s`), then `make_follow_trajectory`. `Plan.start_at` is the shared building block; `GuidedWaypointPlan(start_time_s=...)` uses it too. |
| Path following | `simulator/planner/actions/navigation.py` | `FollowTrajectory`: sends `p(t)` plus a velocity feed-forward. It subclasses `PeriodicTargetStep`, the shared loop that re-sends a moving target; `PursueStep` (pursuit plan) uses the same base. |
| Timed truth | `simulator/helpers/logging/log_reader.py` | `read_true_track_timed`: true track plus boot time, on the same clock as `RIDEstimate.t`. |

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
  (`start_time_s`, `WaitUntil`) use `sim_elapsed_s`, which counts from the first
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
experiments (`RadioModel.noise_std_db` + `Oracle(seed=...)` already exist);
spoof detection by comparing the claimed position with the estimate; a solver
for 3 observers; Doppler / AoA sensors.

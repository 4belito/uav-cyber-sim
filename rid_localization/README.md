# Remote ID Spoofer Localization

A Python simulation framework for **finding a drone that is broadcasting fake (spoofed) Remote ID messages**, using only the physical radio signal it transmits.

Remote ID is the FAA/EASA rule that requires drones to broadcast their identity and position over Wi-Fi or Bluetooth. A spoofer can broadcast a *false* position, so you can't trust the message contents. This project asks: **if a team of observer UAVs listens to the spoofer's signal, how accurately can they locate it from the physics of that signal alone?**

Three physical-layer measurement types are modeled. Each one is simulated, then used to estimate the spoofer's position:

| Measurement | What it tells you | Estimation method |
|---|---|---|
| **RSSI** (received signal strength) | *How far* the transmitter is | RSSI → range → 3-D multilateration |
| **AoA** (angle of arrival) | *Which direction* the signal came from | Antenna-array phase → bearing → least-squares line intersection |
| **Doppler** (frequency shift) | *How fast the range is changing* | Batch Gauss-Newton fit of the spoofer's position and velocity |

On top of these, the project studies **how observers should fly** to localize the spoofer better:

- **Trajectory planning**: optimize observer paths to maximize Doppler Fisher information.
- **Differential game**: a zero-sum game in which the observers try to *gain* information and the spoofer maneuvers to *deny* it, closed in a loop with an Unscented Kalman Filter (UKF).

---

## Table of contents

1. [Quick start](#quick-start)
2. [Project layout](#project-layout)
3. [How the code works](#how-the-code-works)
4. [Package reference (`src/rid_localization`)](#package-reference)
5. [Scripts: what to run](#scripts-what-to-run)
6. [Configuration files](#configuration-files)
7. [Results folder](#results-folder)
8. [Conventions](#conventions)
9. [Extending the project](#extending-the-project)
10. [Known caveats](#known-caveats)

---

## Quick start

**Requirements:** Python ≥ 3.10. `ffmpeg` is optional and only needed to save `.mp4` animations.

```bash
# 1. Create an environment (conda shown; venv works too)
conda create -n rid-localization python=3.12
conda activate rid-localization

# 2. Install the package in editable mode, plus the extra solver libraries
pip install -e .
pip install scipy casadi

# 3. (Optional) for saving MP4 animations
conda install -c conda-forge ffmpeg      # or: brew install ffmpeg
```

> `pip install -e .` installs the `rid_localization` package from `src/`, so the scripts can `import rid_localization` from anywhere. `scipy` and `casadi` are only needed for the trajectory-planning and differential-game parts.

**Run a first simulation** (always run scripts from the project root):

```bash
python scripts/validate_rssi.py        # sanity check: RSSI model vs. analytic formula -> "PASS"
python scripts/run_baseline.py         # 3 observers circle a moving spoofer; plots + 3-D animation
python scripts/run_rssi_localization.py --config configs/rssi_localization_4obs.yaml
```

Most scripts open matplotlib windows. To run headless (e.g., on a server), prefix the command with `MPLBACKEND=Agg`.

---

## Project layout

```
remote_id_localization/
├── configs/                 YAML scenario & experiment definitions
├── scripts/                 Entry points: run experiments, make plots/animations
│   ├── run_*.py             Single-scenario runs and parameter sweeps
│   ├── validate_*.py        Sanity checks of each sensor model
│   ├── plot_*.py            Re-plot saved results
│   ├── trajectory_planning/ Information-optimal observer path planning (Doppler)
│   └── differential_game/   Observer-vs-spoofer zero-sum game + UKF
├── src/rid_localization/    The reusable library (all the actual models)
├── results/                 Generated figures, data (CSV/NPZ) and animations
├── pyproject.toml           Package definition
└── requirements.txt         Core dependencies
```

**Rule of thumb:** the *models* are in `src/`, the *experiments* are in `scripts/`, the *parameters* are in `configs/`, and the *outputs* go to `results/`.

---

## How the code works

Every localization experiment follows the same four-stage pipeline:

```
 configs/*.yaml
      │  load_config()  +  build_simulation()          (config/)
      ▼
┌───────────────┐   positions & velocities over time
│  Simulation   │──────────────────────────────────┐    (core/, vehicles/, trajectories/)
└───────────────┘                                  │
      │                                            │
      ▼                                            │
┌───────────────┐   noisy RSSI / AoA / Doppler     │    (sensors/, propagation/)
│   Sensors     │──────────────────┐               │
└───────────────┘                  │               │
                                   ▼               │
                         ┌──────────────────┐      │
                         │   Localizers     │      │    (localization/)
                         └──────────────────┘      │
                                   │ estimated     │ true
                                   ▼ position      ▼ position
                         ┌─────────────────────────────┐
                         │  Metrics (RMSE, p95, ...)   │  (metrics/)
                         └─────────────────────────────┘
                                   │
                                   ▼
                       Figures / CSV / MP4 in results/   (visualization/)
```

### 1. Simulate the scenario

- A **`Vehicle`** is a spoofer or an observer. Its motion comes from a **`Trajectory`** (`stationary`, `linear` or `circular`).
- **`Simulation`** steps a **`SimulationClock`** from `t = 0` to `duration_s` in steps of `dt_s`. At each step it records every vehicle's position and velocity (and, if enabled, RSSI) into a **`SimulationResult`**.

### 2. Generate measurements

Each sensor takes the true transmitter (spoofer) state and receiver (observer) state and returns a `Measurement`:

- **`RSSISensor`** uses a `LogDistancePropagation` model (free-space loss at a reference distance, then `10·n·log10(d/d0)`), then adds Gaussian noise, calibration bias and a receiver-sensitivity cutoff.
- **`AoASensor`** computes the true direction, rotates it into the observer's body frame (so attitude matters), and computes the phase seen at each element of a `UniformRectangularArray`, with phase noise. A `PhaseDirectionEstimator` turns the phases back into a direction.
- **`DopplerSensor`** computes the one-way Doppler shift `f_D = −(range rate)/λ`, plus noise and an optional frequency bias.

### 3. Estimate the spoofer's position

| Localizer | File | Idea |
|---|---|---|
| `RSSILocalizer` | `localization/rssi_localizer.py` | Invert the path-loss model to get a range per observer (`RSSIRangeEstimator`), then solve linearized multilateration `Ax = b` at every time step (`RangeMultilateration`). |
| `AoALocalizer` | `localization/aoa_localizer.py` | Convert each observer's bearing to the world frame, then find the point closest to all bearing lines (`BearingLineLocalizer`). |
| `DopplerBatchLocalizer` | `localization/doppler_batch.py` | Assume the spoofer moves at constant velocity. Fit its 6-D state `[x0, y0, z0, vx, vy, vz]` to the whole batch of Doppler measurements with damped Gauss-Newton (Levenberg–Marquardt). |

Each localizer also reports **rank** and **condition number**, which show when the observer geometry is too poor to give a unique answer.

### 4. Score the estimate

`compute_localization_metrics()` compares the estimates with the true positions and returns the 3-D, horizontal and vertical RMSE, the mean/median/95th-percentile/max error, and the **availability** (the fraction of time steps with a valid solution).

### Beyond passive localization

- **Trajectory planning (`planning/`)**: observers are modeled as point masses with bounded acceleration. The **Fisher Information Matrix (FIM)** of the Doppler measurements is accumulated over time, and the observers' accelerations are chosen to maximize `log det(FIM)` (D-optimal design). Two solvers are available: `scipy.optimize` (`optimizer.py`) and a CasADi nonlinear program (`casadi_doppler_ocp.py`).
- **Differential game (`differential_game/`)**: the 24-D joint state (3 observers + spoofer, each with position and velocity) evolves under both sides' controls. The stage cost is

  ```
  cost = −information(x) + γ_o‖u_observers‖² − γ_s‖u_spoofer‖²
  ```

  The observers minimize this cost and the spoofer maximizes it. `ilq_zero_sum.py` solves the game with iterative linear-quadratic (iLQ) best responses. `closed_loop_zero_sum.py` re-solves the game in a receding-horizon loop while a **UKF** (`ukf_doppler.py`) estimates the spoofer's state from live Doppler measurements.

---

## Package reference

All library code is in `src/rid_localization/`:

| Subpackage | Responsibility | Key items |
|---|---|---|
| `config/` | Load YAML and build objects from it | `load_config`, `build_simulation`, `build_trajectory`, `build_rssi_sensor` |
| `core/` | Simulation loop and state containers | `Simulation`, `SimulationResult`, `SimulationClock`, `VehicleState`, `WorldState` |
| `vehicles/` | A moving platform (spoofer or observer) | `Vehicle` |
| `trajectories/` | Motion models | `StationaryTrajectory`, `LinearTrajectory`, `CircularTrajectory` |
| `propagation/` | Radio path-loss models | `PropagationModel` (base), `LogDistancePropagation` |
| `sensors/` | Measurement models | `RSSISensor`, `AoASensor`, `DopplerSensor`, `UniformRectangularArray`, `PhaseDirectionEstimator` |
| `localization/` | Position estimators | `RSSILocalizer`, `AoALocalizer`, `DopplerBatchLocalizer`, `RangeMultilateration`, `BearingLineLocalizer` |
| `metrics/` | Accuracy statistics | `compute_localization_metrics`, `LocalizationMetrics` |
| `experiments/` | Reusable Monte-Carlo sweep logic called by the scripts | `run_noise_condition`, `run_geometry_condition`, `run_doppler_trial`, ... |
| `planning/` | Information-optimal observer trajectories | `doppler_information`, `optimize_doppler_trajectories`, `solve_doppler_information_ocp`, `PointMassModel` |
| `differential_game/` | Zero-sum observer-vs-spoofer game and UKF | `GameParameters`, `solve_zero_sum_game`, `run_closed_loop_zero_sum`, `ukf_step` |
| `visualization/` | Plots, 3-D animation, figure export | `ScenarioAnimator`, `save_figure`, `apply_presentation_style` |
| `utils/` | Frame rotations and output paths | `body_to_world`, `world_to_body`, `figure_dir`, `animation_dir` |

### Minimal example in Python

```python
from rid_localization.config.loader import load_config
from rid_localization.config.factory import build_simulation

config = load_config("configs/baseline.yaml")
result = build_simulation(config).run()

print(result.time.shape)               # (N,)
print(result.spoofer_positions[0])     # true spoofer position at t=0
print(result.rssi_dbm["UAV_1"][:5])    # first RSSI samples at observer UAV_1
```

---

## Scripts: what to run

Run every script from the project root as `python scripts/<name>.py`. Each script reads its matching YAML file from `configs/` and writes its output under `results/`.

### Validation (start here)

These check each sensor model against the analytic formula.

| Script | Config | Checks |
|---|---|---|
| `validate_rssi.py` | `rssi_validation.yaml` | Path loss (e.g., −6.02 dB per doubling of distance) |
| `validate_aoa.py` | `aoa_validation.yaml` | Phase → direction recovery |
| `validate_doppler.py` | `doppler_validation.yaml` | Doppler sign and magnitude |

### Single-scenario localization

| Script | Config | Output |
|---|---|---|
| `run_baseline.py` | `baseline.yaml` | Distance/RSSI history and 3-D animation |
| `run_rssi_localization.py --config <yaml>` | `rssi_localization_{3,4}obs.yaml` | RSSI localization (3 vs. 4 observers) |
| `run_aoa_localization.py` | `aoa_localization.yaml` | AoA localization |
| `run_doppler_localization.py` | `doppler_localization.yaml` | Doppler batch localization |

### Parameter sweeps (Monte-Carlo experiments)

| Measurement | Script | What is varied |
|---|---|---|
| RSSI | `run_rssi_noise_experiment.py` | Measurement noise (dB) |
| RSSI | `run_rssi_geometry_experiment.py` | Observer geometry |
| RSSI | `run_rssi_observer_count_experiment.py` | Number of observers |
| AoA | `run_aoa_phase_noise_experiment.py` | Phase noise (deg) |
| AoA | `run_aoa_geometry_experiment.py` | Observer geometry |
| AoA | `run_aoa_observer_count_experiment.py` | Number of observers |
| AoA | `run_aoa_array_experiment.py` | Antenna array size and spacing |
| AoA | `run_aoa_attitude_experiment.py` | Observer attitude errors |
| Doppler | `run_doppler_experiments.py` | Noise, geometry, observer count, observer speed, frequency bias |

Use `plot_rssi_results.py`, `plot_aoa_results.py`, `plot_doppler_results.py` and `plot_observer_geometries.py` to re-plot saved results without re-running the sweeps.

### Trajectory planning (`scripts/trajectory_planning/`)

| Script | Purpose |
|---|---|
| `validate_doppler_fim.py` | Check the Doppler Jacobian and FIM numerically |
| `validate_doppler_ocp.py` | Check the CasADi optimal-control problem |
| `run_doppler_trajectory_optimization.py` | Optimize observer accelerations to maximize information |
| `run_long_scenario.py` | Compare planning strategies (constant velocity, circular, geometry-based, optimized) over a long mission |
| `plot_long_scenario.py`, `animate_*.py` | Figures and animations of the above |

### Differential game (`scripts/differential_game/`)

| Script | Purpose |
|---|---|
| `run_experiment_suite.py` | Open-loop game cases (e.g., passive vs. adversarial spoofer) |
| `run_closed_loop_zero_sum_ukf.py` | One receding-horizon game + UKF run |
| `run_closed_loop_ukf_suite.py` | Batch of closed-loop cases |
| `replay_bayesian_estimators.py`, `replay_robust_estimators.py` | Re-run alternative estimators on saved trajectories |
| `diagnose_estimator_failures.py` | Inspect cases where the estimator diverged |
| `plot_*.py`, `animate_*.py` | Figures and animations |

> `run_doppler_zero_sum_game.py` is an early standalone prototype. It imports its own local copies of `game_model.py` and `ilq_zero_sum.py` in the same folder, **not** the versions in `src/`. Use the scripts listed in the table above for current work.

---

## Configuration files

Scenarios are described in YAML. Below is the annotated `configs/baseline.yaml`:

```yaml
simulation:
  duration_s: 60.0          # total simulated time
  dt_s: 0.1                 # time step

radio:
  tx_power_dbm: 20.0        # spoofer transmit power
  carrier_frequency_hz: 2.437e9   # Wi-Fi channel 6

propagation:
  type: log_distance
  path_loss_exponent: 2.0   # 2 = free space; larger = more attenuation

sensors:
  rssi:
    enabled: true
    measurement_std_db: 0.0 # Gaussian RSSI noise
    calibration_bias_db: 0.0
    sensitivity_dbm: null   # receiver cutoff (null = none)

spoofer:
  id: SPOOFER
  trajectory:
    type: linear
    initial_position_m: [-150.0, -80.0, 80.0]
    velocity_mps: [5.0, 2.0, 0.2]

observers:                  # any number of observers
  - id: UAV_1
    trajectory:
      type: circular
      center_m: [0.0, 0.0, 100.0]
      radius_m: 180.0
      speed_mps: 10.0
      initial_angle_deg: 0.0
      clockwise: false

visualization:
  animate: true
  diagnostic_plots: false
```

Experiment configs (`*_experiment.yaml`, `doppler_experiments.yaml`) reference a base scenario and list the values to sweep, for example:

```yaml
experiment:
  base_config: configs/doppler_localization.yaml
  monte_carlo_trials: 3
  base_seed: 9000
  frequency_noise_hz: [...]
  observer_counts: [...]
```

Set `random_seed` / `base_seed` to make results reproducible.

---

## Results folder

Outputs are organized as `results/<measurement>/<experiment>/{figures,data,animations}`:

```
results/
├── baseline/
├── rssi/      ideal, noise, geometry, observer_count, filtering
├── aoa/       ideal, noise, geometry, observer_count, array, attitude, filtering
└── doppler/   ideal, noise, geometry, observer_count, mobility, frequency_bias,
               filtering, trajectory_planning, differential_game
```

Data is saved as `.csv` (summary tables) and `.npz` (NumPy arrays; load with `np.load(path)`). Figures are saved as `.png`/`.pdf`, and animations as `.mp4`. The helpers in `utils/paths.py` create these folders automatically.

---

## Conventions

- **Units are in the variable names:** `_m` (meters), `_mps` (m/s), `_s` (seconds), `_hz`, `_db`, `_dbm`, `_deg`, `_rad`.
- **Frames:** positions are in a local world frame (x, y, z up), in meters. AoA arrays live in the observer **body frame**; use `utils/rotation.py` (`body_to_world`, `world_to_body`) to convert.
- **Doppler sign:** `range_rate > 0` means the vehicles are moving apart, and `doppler_hz > 0` means they are closing (`f_D = −range_rate / λ`). This is a one-way link, not radar.
- **Missing measurements** (e.g., below receiver sensitivity) are stored as `NaN`.
- **Observer IDs** must be unique and are used as dictionary keys throughout (`result.observer_positions["UAV_1"]`).

---

## Extending the project

- **New trajectory type:** subclass `trajectories/base.py:Trajectory`, then register its `type:` string in `config/factory.py:build_trajectory`.
- **New propagation model:** subclass `propagation/base.py:PropagationModel` (implement `received_power_dbm`) and add it to `build_propagation_model`.
- **New sensor:** follow the `measure(observer_id, timestamp, tx_state, rx_state) -> Measurement` pattern used in `sensors/`.
- **New experiment:** put the reusable trial and condition logic in `experiments/`, a thin runner in `scripts/run_<name>.py`, its parameters in `configs/<name>.yaml`, and write outputs through `utils/paths.py`.

---

## Known caveats

- `pyproject.toml` lists only `numpy`, `matplotlib` and `PyYAML`. Planning and game scripts also need `scipy` and `casadi`.
- `results/fusion/` is a placeholder for future multi-sensor fusion experiments. There is no fusion code yet.
- `scripts/trajectory_planning/run_monte_carlo.py` is currently empty.
- `environment_broken_backup.yml` is an old conda export kept for reference. Use the Quick-start steps instead.

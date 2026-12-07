"""
Compare archived Doppler-game runs without changing or rerunning the scenario.

After each run, archive its `simulator/data/` directory before launching the
next one, then run:

    python -m tools.compare_game_runs <gazebo-data> <novis-data>

The report compares actual tracks at matching launch-relative times, actual
tracks against each run's latest game plan, and the spoofer's UKF estimate error
when localization logs are present. `--json-output` writes the same metrics as
JSON.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import numpy.typing as npt

from simulator.helpers.coordinates import ENU, GRA
from simulator.helpers.logging.log_reader import read_sim_epoch, read_true_track_timed
from simulator.localization.estimate import RIDEstimate, read_rid_estimates
from simulator.localization.metrics import localization_metrics

FloatArray = npt.NDArray[np.float64]
JsonObject = dict[str, object]


@dataclass(frozen=True)
class Track:
    """A vehicle's ENU truth track, with times relative to launch."""

    times_s: FloatArray
    positions_enu_m: FloatArray
    epoch_s: float


@dataclass(frozen=True)
class LoggedPlan:
    """One logged game plan, with its start time relative to vehicle launch."""

    t0_s: float
    dt_s: float
    positions_enu_m: FloatArray


@dataclass(frozen=True)
class GameRun:
    """Read-only game data loaded from one archived `simulator/data/` folder."""

    path: Path
    label: str
    manifest: JsonObject
    origin: GRA
    sysids: tuple[int, ...]
    spoofer_sysid: int
    game_case: str
    game_start_s: float
    duration_s: float
    tracks: dict[int, Track]
    plans: dict[int, list[LoggedPlan]]
    estimates: list[RIDEstimate]


def _object(value: object, description: str) -> JsonObject:
    if not isinstance(value, dict):
        raise ValueError(f"{description} must be a JSON object")
    result: JsonObject = {}
    for key, item in value.items():
        if not isinstance(key, str):
            raise ValueError(f"{description} contains a non-string key")
        result[key] = item
    return result


def _number(value: object, description: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{description} must be numeric")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{description} must be finite")
    return number


def _integer(value: object, description: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{description} must be an integer")
    return value


def _string(value: object, description: str) -> str:
    if not isinstance(value, str):
        raise ValueError(f"{description} must be a string")
    return value


def _strings(value: object, description: str) -> list[str]:
    if not isinstance(value, list):
        raise ValueError(f"{description} must be a list of strings")
    result: list[str] = []
    for item in value:
        if not isinstance(item, str):
            raise ValueError(f"{description} must be a list of strings")
        result.append(item)
    return result


def _read_object(path: Path) -> JsonObject:
    try:
        raw: object = json.loads(path.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"could not read JSON object {path}: {exc}") from exc
    return _object(raw, str(path))


def _read_jsonl(path: Path) -> list[JsonObject]:
    records: list[JsonObject] = []
    try:
        with path.open() as stream:
            for line_number, line in enumerate(stream, start=1):
                if not line.strip():
                    continue
                try:
                    raw: object = json.loads(line)
                except json.JSONDecodeError as exc:
                    raise ValueError(
                        f"{path}:{line_number}: invalid JSON: {exc}"
                    ) from exc
                records.append(_object(raw, f"{path}:{line_number}"))
    except OSError as exc:
        raise ValueError(f"could not read {path}: {exc}") from exc
    return records


def _scenario_signature(manifest: JsonObject) -> str:
    """Serialize scenario settings, excluding expected backend/run differences."""
    signature = dict(manifest)
    for key in ("created_unix", "run", "speedup", "visualizer"):
        signature.pop(key, None)

    raw_clock = signature.get("clock")
    if raw_clock is not None:
        clock = dict(_object(raw_clock, "manifest.clock"))
        clock.pop("visualizer", None)
        signature["clock"] = clock

    raw_vehicles = signature.get("vehicles")
    if raw_vehicles is not None:
        vehicles = _object(raw_vehicles, "manifest.vehicles")
        comparable: dict[str, object] = {}
        for sysid, raw_vehicle in vehicles.items():
            vehicle = dict(_object(raw_vehicle, f"manifest.vehicles.{sysid}"))
            vehicle.pop("model", None)
            comparable[sysid] = vehicle
        signature["vehicles"] = comparable
    return json.dumps(signature, sort_keys=True, allow_nan=True)


def _read_game_config(
    manifest: JsonObject,
) -> tuple[tuple[int, ...], int, str, float, float]:
    vehicles = _object(manifest.get("vehicles"), "manifest.vehicles")
    sysids: list[int] = []
    spoofer_sysids: list[int] = []
    common_settings: str | None = None
    common_case: str | None = None
    common_start: float | None = None
    common_duration: float | None = None

    for sysid_text, raw_vehicle in vehicles.items():
        try:
            sysid = int(sysid_text)
        except ValueError as exc:
            raise ValueError(f"invalid vehicle sysid {sysid_text!r}") from exc
        vehicle = _object(raw_vehicle, f"manifest.vehicles.{sysid_text}")
        plan = _object(vehicle.get("plan_spec"), f"vehicle {sysid} plan_spec")
        if plan.get("plan_class") != "GamePlan":
            continue
        kwargs = _object(plan.get("kwargs"), f"vehicle {sysid} GamePlan kwargs")
        side = kwargs.get("side")
        if side == "spoofer":
            spoofer_sysids.append(sysid)
        elif side != "observers":
            raise ValueError(f"vehicle {sysid} has unknown GamePlan side {side!r}")

        case = kwargs.get("case")
        if not isinstance(case, str):
            raise ValueError(f"vehicle {sysid} GamePlan case must be a string")
        start = _number(kwargs.get("fly_not_before_s"), "fly_not_before_s")
        duration = _number(kwargs.get("duration_s"), "duration_s")
        settings = kwargs.get("settings")
        settings_json = json.dumps(settings, sort_keys=True, allow_nan=True)
        if common_case is None:
            common_case, common_start, common_duration = case, start, duration
            common_settings = settings_json
        elif (
            case != common_case
            or start != common_start
            or duration != common_duration
            or settings_json != common_settings
        ):
            raise ValueError("vehicles in one run have inconsistent game settings")

        sysids.append(sysid)

    if not spoofer_sysids:
        raise ValueError("manifest has no spoofer GamePlan")
    if len(spoofer_sysids) != 1:
        raise ValueError("manifest must have exactly one spoofer GamePlan")
    if common_case is None or common_start is None or common_duration is None:
        raise ValueError("manifest has no game vehicles")
    return (
        tuple(sorted(sysids)),
        spoofer_sysids[0],
        common_case,
        common_start,
        common_duration,
    )


def _read_origin(manifest: JsonObject) -> GRA:
    origin = _object(manifest.get("gra_origin"), "manifest.gra_origin")
    return GRA(
        _number(origin.get("lat"), "gra_origin.lat"),
        _number(origin.get("lon"), "gra_origin.lon"),
        _number(origin.get("alt"), "gra_origin.alt"),
    )


def _read_track(data_dir: Path, sysid: int, origin: GRA) -> Track:
    msgs_dir = data_dir / "msgs"
    epoch = read_sim_epoch(msgs_dir, sysid)
    if epoch is None:
        raise ValueError(f"{msgs_dir / f'veh_{sysid}.jsonl'} has no sim_epoch record")
    absolute_times, positions = read_true_track_timed(msgs_dir, sysid, origin)
    if len(absolute_times) < 2:
        raise ValueError(f"{msgs_dir / f'veh_{sysid}.jsonl'} has fewer than 2 fixes")

    times = np.asarray(absolute_times, dtype=np.float64) - epoch
    points = np.asarray([list(position) for position in positions], dtype=np.float64)
    order = np.argsort(times, kind="stable")
    times, points = times[order], points[order]
    unique_times, unique_indexes = np.unique(times, return_index=True)
    times, points = unique_times, points[unique_indexes]
    if len(times) < 2:
        raise ValueError(
            f"{msgs_dir / f'veh_{sysid}.jsonl'} has fewer than 2 unique times"
        )
    return Track(times, points, epoch)


def _read_plans(data_dir: Path, sysid: int, epoch: float) -> list[LoggedPlan]:
    path = data_dir / "game_plans" / f"veh_{sysid}.jsonl"
    if not path.exists():
        return []
    plans: list[LoggedPlan] = []
    for record in _read_jsonl(path):
        if record.get("type") != "game_plan":
            continue
        t0 = _number(record.get("t0"), f"{path}:t0") - epoch
        dt = _number(record.get("dt"), f"{path}:dt")
        raw_positions = record.get("positions")
        if not isinstance(raw_positions, list) or len(raw_positions) < 2:
            raise ValueError(f"{path}: each game plan needs at least 2 positions")
        points: list[list[float]] = []
        for row in raw_positions:
            if not isinstance(row, list) or len(row) != 3:
                raise ValueError(f"{path}: plan positions must be 3-D vectors")
            points.append([_number(value, f"{path}:position") for value in row])
        if dt <= 0.0:
            raise ValueError(f"{path}: plan dt must be positive")
        plans.append(LoggedPlan(t0, dt, np.asarray(points, dtype=np.float64)))
    return sorted(plans, key=lambda plan: plan.t0_s)


def _read_estimates(data_dir: Path) -> list[RIDEstimate]:
    estimates: list[RIDEstimate] = []
    for path in sorted(data_dir.glob("rid_estimates_*.jsonl")):
        estimates.extend(read_rid_estimates(path))
    return estimates


def load_run(data_dir: Path) -> GameRun:
    """Load one archived data folder and validate its game logs."""
    manifest = _read_object(data_dir / "manifest.json")
    sysids, spoofer_sysid, case, game_start, duration = _read_game_config(manifest)
    origin = _read_origin(manifest)
    tracks = {sysid: _read_track(data_dir, sysid, origin) for sysid in sysids}
    plans = {
        sysid: _read_plans(data_dir, sysid, tracks[sysid].epoch_s) for sysid in sysids
    }
    estimates = _read_estimates(data_dir)
    visualizer = manifest.get("visualizer")
    label = visualizer if isinstance(visualizer, str) else data_dir.name
    return GameRun(
        path=data_dir,
        label=label,
        manifest=manifest,
        origin=origin,
        sysids=sysids,
        spoofer_sysid=spoofer_sysid,
        game_case=case,
        game_start_s=game_start,
        duration_s=duration,
        tracks=tracks,
        plans=plans,
        estimates=estimates,
    )


def _error_summary(errors_m: FloatArray, duration_s: float) -> JsonObject | None:
    if len(errors_m) == 0:
        return None
    return {
        "samples": int(len(errors_m)),
        "duration_s": float(duration_s),
        "rmse_m": float(np.sqrt(np.mean(errors_m**2))),
        "mean_m": float(np.mean(errors_m)),
        "median_m": float(np.median(errors_m)),
        "p95_m": float(np.percentile(errors_m, 95)),
        "max_m": float(np.max(errors_m)),
    }


def _sample_positions(track: Track, query_times: FloatArray) -> FloatArray:
    return np.column_stack(
        [
            np.interp(query_times, track.times_s, track.positions_enu_m[:, axis])
            for axis in range(3)
        ]
    )


def _actual_track_difference(
    run_a: GameRun, run_b: GameRun, sysid: int
) -> JsonObject | None:
    track_a, track_b = run_a.tracks[sysid], run_b.tracks[sysid]
    start = max(
        run_a.game_start_s,
        run_b.game_start_s,
        float(track_a.times_s[0]),
        float(track_b.times_s[0]),
    )
    end = min(
        run_a.game_start_s + run_a.duration_s,
        run_b.game_start_s + run_b.duration_s,
        float(track_a.times_s[-1]),
        float(track_b.times_s[-1]),
    )
    if end <= start:
        return None
    times = np.unique(
        np.concatenate(
            (
                np.asarray([start, end]),
                track_a.times_s[(track_a.times_s >= start) & (track_a.times_s <= end)],
                track_b.times_s[(track_b.times_s >= start) & (track_b.times_s <= end)],
            )
        )
    )
    errors = np.linalg.norm(
        _sample_positions(track_a, times) - _sample_positions(track_b, times), axis=1
    )
    return _error_summary(errors, end - start)


def _planned_positions(
    plans: list[LoggedPlan], query_times: FloatArray
) -> tuple[FloatArray, npt.NDArray[np.bool_]]:
    result = np.full((len(query_times), 3), np.nan, dtype=np.float64)
    if not plans:
        return result, np.zeros(len(query_times), dtype=np.bool_)
    starts = np.asarray([plan.t0_s for plan in plans], dtype=np.float64)
    selected = np.searchsorted(starts, query_times, side="right") - 1
    valid = selected >= 0
    for sample_index in np.flatnonzero(valid):
        plan = plans[int(selected[sample_index])]
        step = (query_times[sample_index] - plan.t0_s) / plan.dt_s
        step = float(np.clip(step, 0.0, len(plan.positions_enu_m) - 1))
        lower = min(int(math.floor(step)), len(plan.positions_enu_m) - 2)
        fraction = step - lower
        result[sample_index] = (1.0 - fraction) * plan.positions_enu_m[
            lower
        ] + fraction * plan.positions_enu_m[lower + 1]
    return result, valid


def _plan_tracking_error(run: GameRun, sysid: int) -> JsonObject | None:
    track = run.tracks[sysid]
    end = run.game_start_s + run.duration_s
    in_game = (track.times_s >= run.game_start_s) & (track.times_s <= end)
    times = track.times_s[in_game]
    actual = track.positions_enu_m[in_game]
    planned, valid = _planned_positions(run.plans[sysid], times)
    if not np.any(valid):
        return None
    errors = np.linalg.norm(actual[valid] - planned[valid], axis=1)
    span = (
        float(times[valid][-1] - times[valid][0])
        if np.count_nonzero(valid) > 1
        else 0.0
    )
    return _error_summary(errors, span)


def _ukf_error(run: GameRun) -> JsonObject | None:
    sysid = run.spoofer_sysid
    track = run.tracks[sysid]
    estimates = [
        estimate
        for estimate in run.estimates
        if estimate.tx_sysid == sysid
        and run.game_start_s
        <= estimate.t - track.epoch_s
        <= run.game_start_s + run.duration_s
    ]
    metrics = localization_metrics(
        estimates,
        [float(time_s + track.epoch_s) for time_s in track.times_s],
        [ENU(*point.tolist()) for point in track.positions_enu_m],
    )
    if metrics is None:
        return None
    error = metrics.error_m
    return {
        "estimates": int(len(error)),
        "rmse_3d_m": float(np.sqrt(np.mean(error**2))),
        "median_3d_m": float(np.median(error)),
        "p95_3d_m": float(np.percentile(error, 95)),
        "max_3d_m": float(np.max(error)),
        "rmse_horizontal_m": float(np.sqrt(np.mean(metrics.horizontal_error_m**2))),
    }


def _scenario_warnings(run_a: GameRun, run_b: GameRun) -> list[str]:
    warnings: list[str] = []
    if _scenario_signature(run_a.manifest) != _scenario_signature(run_b.manifest):
        warnings.append(
            "scenario or code manifests differ beyond backend-specific metadata"
        )
    if run_a.game_case != run_b.game_case:
        warnings.append(f"game cases differ: {run_a.game_case} vs {run_b.game_case}")
    if run_a.game_start_s != run_b.game_start_s or run_a.duration_s != run_b.duration_s:
        warnings.append("game start time or duration differs")
    return warnings


def compare_runs(run_a: GameRun, run_b: GameRun) -> JsonObject:
    """Compare two runs on launch-relative game time."""
    if run_a.sysids != run_b.sysids:
        raise ValueError(f"vehicle sysids differ: {run_a.sysids} vs {run_b.sysids}")
    if run_a.spoofer_sysid != run_b.spoofer_sysid:
        raise ValueError("spoofer sysids differ between runs")
    if not np.allclose(
        np.asarray(run_a.origin, dtype=np.float64),
        np.asarray(run_b.origin, dtype=np.float64),
        rtol=0.0,
        atol=1e-8,
    ):
        raise ValueError("run origins differ; ENU positions cannot be compared")

    actual_track = {
        str(sysid): _actual_track_difference(run_a, run_b, sysid)
        for sysid in run_a.sysids
    }
    tracking_a = {
        str(sysid): _plan_tracking_error(run_a, sysid) for sysid in run_a.sysids
    }
    tracking_b = {
        str(sysid): _plan_tracking_error(run_b, sysid) for sysid in run_b.sysids
    }
    ukf_a, ukf_b = _ukf_error(run_a), _ukf_error(run_b)
    data_warnings: list[str] = []
    for sysid, metric in actual_track.items():
        if metric is None:
            data_warnings.append(f"vehicle {sysid} has no shared game-window track")
    for run, tracking in ((run_a, tracking_a), (run_b, tracking_b)):
        for sysid, metric in tracking.items():
            if metric is None:
                data_warnings.append(
                    f"{run.label} vehicle {sysid} has no game-plan coverage"
                )
    if ukf_a is None:
        data_warnings.append(f"{run_a.label} has no scorable UKF estimates")
    if ukf_b is None:
        data_warnings.append(f"{run_b.label} has no scorable UKF estimates")

    return {
        "run_a": {"label": run_a.label, "path": str(run_a.path)},
        "run_b": {"label": run_b.label, "path": str(run_b.path)},
        "game": {
            "case_a": run_a.game_case,
            "case_b": run_b.game_case,
            "spoofer_sysid": run_a.spoofer_sysid,
            "duration_a_s": run_a.duration_s,
            "duration_b_s": run_b.duration_s,
        },
        "scenario_warnings": _scenario_warnings(run_a, run_b),
        "data_warnings": data_warnings,
        "actual_track_difference": actual_track,
        "plan_tracking_error": {
            "run_a": tracking_a,
            "run_b": tracking_b,
        },
        "ukf_error": {"run_a": ukf_a, "run_b": ukf_b},
    }


def print_report(report: JsonObject) -> None:
    """Print the trajectory and tracking metrics in a concise text report."""
    run_a = _object(report["run_a"], "report.run_a")
    run_b = _object(report["run_b"], "report.run_b")
    label_a = _string(run_a.get("label"), "report.run_a.label")
    label_b = _string(run_b.get("label"), "report.run_b.label")
    print(f"Game run comparison: {label_a} vs {label_b}")
    warnings = [
        *_strings(report["scenario_warnings"], "scenario_warnings"),
        *_strings(report["data_warnings"], "data_warnings"),
    ]
    for warning in warnings:
        print(f"WARNING: {warning}")

    track_metrics = _object(report["actual_track_difference"], "track metrics")
    print("\nActual track difference (time-aligned, game window):")
    print(f"{'sysid':>5} {'samples':>8} {'RMSE m':>10} {'p95 m':>10} {'max m':>10}")
    for sysid, raw_metric in track_metrics.items():
        if raw_metric is None:
            print(f"{sysid:>5} {'n/a':>8}")
            continue
        metric = _object(raw_metric, f"actual track metric {sysid}")
        print(
            f"{sysid:>5} "
            f"{_integer(metric.get('samples'), 'samples'):>8} "
            f"{_number(metric.get('rmse_m'), 'rmse_m'):>10.2f} "
            f"{_number(metric.get('p95_m'), 'p95_m'):>10.2f} "
            f"{_number(metric.get('max_m'), 'max_m'):>10.2f}"
        )

    for run_key, run_label in (("run_a", label_a), ("run_b", label_b)):
        run_metrics = _object(
            _object(report["plan_tracking_error"], "plan tracking")[run_key],
            f"plan tracking {run_key}",
        )
        print(f"\nPlanned-vs-flown tracking error ({run_label}):")
        print(f"{'sysid':>5} {'samples':>8} {'RMSE m':>10} {'p95 m':>10} {'max m':>10}")
        for sysid, raw_metric in run_metrics.items():
            if raw_metric is None:
                print(f"{sysid:>5} {'n/a':>8} (no plan samples)")
                continue
            metric = _object(raw_metric, f"plan tracking metric {sysid}")
            print(
                f"{sysid:>5} "
                f"{_integer(metric.get('samples'), 'samples'):>8} "
                f"{_number(metric.get('rmse_m'), 'rmse_m'):>10.2f} "
                f"{_number(metric.get('p95_m'), 'p95_m'):>10.2f} "
                f"{_number(metric.get('max_m'), 'max_m'):>10.2f}"
            )

    ukf_metrics = _object(report["ukf_error"], "UKF metrics")
    print("\nObserver UKF error against spoofer truth:")
    for run_key, run_label in (("run_a", label_a), ("run_b", label_b)):
        raw_metric = ukf_metrics[run_key]
        if raw_metric is None:
            print(f"  {run_label}: n/a (no scored estimates)")
            continue
        metric = _object(raw_metric, f"UKF metric {run_key}")
        print(
            f"  {run_label}: RMSE "
            f"{_number(metric.get('rmse_3d_m'), 'rmse_3d_m'):.2f} m, "
            f"horizontal RMSE "
            f"{_number(metric.get('rmse_horizontal_m'), 'rmse_horizontal_m'):.2f} m, "
            f"p95 {_number(metric.get('p95_3d_m'), 'p95_3d_m'):.2f} m"
        )


def main() -> None:
    """Load two archived data folders and report their game-run differences."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("run_a", type=Path, help="first archived simulator/data folder")
    parser.add_argument(
        "run_b", type=Path, help="second archived simulator/data folder"
    )
    parser.add_argument(
        "--json-output",
        type=Path,
        help="optional path to write the metrics as JSON",
    )
    args = parser.parse_args()
    try:
        report = compare_runs(load_run(args.run_a), load_run(args.run_b))
    except ValueError as exc:
        parser.error(str(exc))
    print_report(report)
    if args.json_output is not None:
        args.json_output.write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n"
        )


if __name__ == "__main__":
    main()

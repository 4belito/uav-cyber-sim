"""Tests for comparing archived game-run data."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from simulator.helpers.coordinates import ENU, GRA
from tools.compare_game_runs import compare_runs, load_run

ORIGIN = GRA(-35.363328, 149.1652241, 0.0)
SYSIDS = (1, 2)
GAME_START_S = 5.0
GAME_DURATION_S = 4.0


def _game_kwargs(side: str) -> dict[str, object]:
    return {
        "side": side,
        "case": "optimal_observers",
        "fly_not_before_s": GAME_START_S,
        "duration_s": GAME_DURATION_S,
        "settings": {"scale": 1.0, "seed": 42},
    }


def _manifest(visualizer: str) -> dict[str, object]:
    vehicles: dict[str, object] = {}
    for sysid, side in ((1, "observers"), (2, "spoofer")):
        vehicles[str(sysid)] = {
            "model": "gazebo-iris" if visualizer == "Gazebo" else "copter-iris",
            "home": {"x": float(sysid), "y": 0.0, "z": 0.0, "heading": 0.0},
            "plan_spec": {
                "plan_class": "GamePlan",
                "kwargs": _game_kwargs(side),
            },
        }
    return {
        "schema_version": 1,
        "visualizer": visualizer,
        "speedup": 1.0,
        "gra_origin": {"lat": ORIGIN.lat, "lon": ORIGIN.lon, "alt": ORIGIN.alt},
        "clock": {
            "seed": 7,
            "step_s": 0.01,
            "start_time": "2026-01-01T00:00:00+00:00",
            "visualizer": {"name": visualizer, "seed": 123},
        },
        "oracle": {"network_sim": False},
        "vehicles": vehicles,
    }


def _point(sysid: int, elapsed_s: float, backend_offset_m: float) -> ENU:
    if sysid == 1:
        return ENU(elapsed_s - GAME_START_S + backend_offset_m, 0.0, 20.0)
    return ENU(10.0 + elapsed_s - GAME_START_S + backend_offset_m, 2.0, 20.0)


def _mapping(value: object) -> dict[str, object]:
    if not isinstance(value, dict):
        raise AssertionError(f"expected a mapping, got {type(value).__name__}")
    result: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str):
            raise AssertionError("expected string mapping keys")
        result[key] = item
    return result


def _float_field(mapping: dict[str, object], key: str) -> float:
    value = mapping[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise AssertionError(f"expected numeric {key}")
    return float(value)


def _write_run(
    root: Path,
    visualizer: str,
    epoch_s: float,
    offset_m: float,
    sample_times: list[float] | None = None,
) -> None:
    root.mkdir()
    (root / "msgs").mkdir()
    (root / "game_plans").mkdir()
    (root / "manifest.json").write_text(json.dumps(_manifest(visualizer)))

    for sysid in SYSIDS:
        msg_path = root / "msgs" / f"veh_{sysid}.jsonl"
        records: list[dict[str, object]] = [{"type": "sim_epoch", "t": epoch_s}]
        times = sample_times or [0.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0]
        for elapsed_s in times:
            point = ORIGIN.to_abs(_point(sysid, elapsed_s, offset_m))
            lat, lon, alt_mm = point.to_global_int()
            records.append(
                {
                    "type": "mavlink_in",
                    "msg_type": "GLOBAL_POSITION_INT",
                    "data": {
                        "time_boot_ms": int((epoch_s + elapsed_s) * 1000),
                        "lat": lat,
                        "lon": lon,
                        "alt": alt_mm,
                    },
                }
            )
        msg_path.write_text("".join(json.dumps(record) + "\n" for record in records))

        planned = [
            list(_point(sysid, elapsed_s, offset_m)) for elapsed_s in range(5, 10)
        ]
        plan = {
            "type": "game_plan",
            "side": "observers" if sysid == 1 else "spoofer",
            "clock": epoch_s + GAME_START_S,
            "t0": epoch_s + GAME_START_S,
            "dt": 1.0,
            "positions": planned,
        }
        (root / "game_plans" / f"veh_{sysid}.jsonl").write_text(json.dumps(plan) + "\n")

    estimate = {
        "t": epoch_s + 6.0,
        "tx_sysid": 2,
        "enu": list(_point(2, 6.0, offset_m)),
        "std_m": 1.0,
    }
    (root / "rid_estimates_localizer.jsonl").write_text(json.dumps(estimate) + "\n")


class CompareGameRunsTests(unittest.TestCase):
    """Compare game telemetry after accounting for each run's clock epoch."""

    def test_alignment_and_metrics_use_launch_relative_time(self) -> None:
        """Different boot epochs still align, and known offsets score correctly."""
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            run_a_path, run_b_path = root / "gazebo", root / "novis"
            _write_run(run_a_path, "Gazebo", epoch_s=2.0, offset_m=0.0)
            _write_run(
                run_b_path,
                "NoVisualizer",
                epoch_s=12.0,
                offset_m=1.0,
                sample_times=[0.0, 5.0, 5.5, 6.5, 7.5, 9.0, 10.0],
            )

            report = compare_runs(load_run(run_a_path), load_run(run_b_path))

        json.dumps(report, allow_nan=False)
        self.assertEqual(report["scenario_warnings"], [])
        actual = _mapping(report["actual_track_difference"])
        for metric in actual.values():
            self.assertAlmostEqual(
                _float_field(_mapping(metric), "rmse_m"), 1.0, delta=0.03
            )

        tracking = _mapping(report["plan_tracking_error"])
        for run in tracking.values():
            for metric in _mapping(run).values():
                self.assertLess(_float_field(_mapping(metric), "rmse_m"), 0.03)

        ukf = _mapping(report["ukf_error"])
        for metric_value in ukf.values():
            metric = _mapping(metric_value)
            self.assertEqual(metric["estimates"], 1)
            self.assertLess(_float_field(metric, "rmse_3d_m"), 0.03)

    def test_missing_plan_and_estimate_logs_are_unavailable(self) -> None:
        """Missing optional diagnostic logs are not reported as zero error."""
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir)
            run_a_path, run_b_path = root / "gazebo", root / "novis"
            _write_run(run_a_path, "Gazebo", epoch_s=2.0, offset_m=0.0)
            _write_run(run_b_path, "NoVisualizer", epoch_s=12.0, offset_m=0.0)
            (run_a_path / "game_plans" / "veh_1.jsonl").unlink()
            (run_a_path / "rid_estimates_localizer.jsonl").unlink()

            report = compare_runs(load_run(run_a_path), load_run(run_b_path))

        tracking = _mapping(report["plan_tracking_error"])
        run_a_tracking = _mapping(tracking["run_a"])
        self.assertIsNone(run_a_tracking["1"])
        self.assertTrue(report["data_warnings"])
        ukf = _mapping(report["ukf_error"])
        self.assertIsNone(ukf["run_a"])

    def test_missing_epoch_is_reported_as_invalid_input(self) -> None:
        """Reject tracks whose timestamps cannot be aligned to launch."""
        with tempfile.TemporaryDirectory() as temp_dir:
            root = Path(temp_dir) / "gazebo"
            _write_run(root, "Gazebo", epoch_s=2.0, offset_m=0.0)
            path = root / "msgs" / "veh_1.jsonl"
            records = [
                json.loads(line)
                for line in path.read_text().splitlines()
                if json.loads(line).get("type") != "sim_epoch"
            ]
            path.write_text("".join(json.dumps(record) + "\n" for record in records))

            with self.assertRaisesRegex(ValueError, "no sim_epoch record"):
                load_run(root)


if __name__ == "__main__":
    unittest.main()

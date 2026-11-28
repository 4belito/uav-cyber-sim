from __future__ import annotations

import csv
from pathlib import Path
import numpy as np

from rid_localization.differential_game.experiment_suite import ExperimentConfig, run_case

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results" / "doppler" / "differential_game"
CASES = [
    ("random_random", "Random observers / random spoofer", "random", "random"),
    ("optimal_observers", "Information-aware observers / random spoofer", "optimal", "random"),
    ("optimal_spoofer", "Random observers / evasive spoofer", "random", "optimal"),
    ("zero_sum", "Zero-sum differential game", "optimal", "optimal"),
]


def main():
    c = ExperimentConfig(
        mission_s=60.0,
        dt=0.5,
        game_max_iter=18,
        game_step_size=0.15,
        game_tol=1.0e-3,
        localization_window_s=8.0,
        localization_min_samples=8,
        doppler_noise_std_hz=1.0,
        random_seed=42,
        measurement_noise_seed=2026,
    )

    rows = []
    print("=" * 118)
    print("FOUR-CASE DOPPLER DIFFERENTIAL-GAME + SINGLE-REALIZATION LOCALIZATION STUDY")
    print("=" * 118)
    print(f"Mission: {c.mission_s:.1f} s | dt: {c.dt:.2f} s | estimator window: {c.localization_window_s:.1f} s")
    print(f"Doppler sigma: {c.doppler_noise_std_hz:.2f} Hz | trajectory seed: {c.random_seed} | noise seed: {c.measurement_noise_seed}")

    for name, title, om, sm in CASES:
        print("\n" + "=" * 100)
        print(title)
        print("=" * 100)
        r = run_case(name, om, sm, c, c.random_seed)

        d = OUT / "runs" / name
        d.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(d / "trajectory.npz", **{k: v for k, v in r.items() if isinstance(v, np.ndarray)})

        row = {
            "case": name,
            "position_rmse_m": float(r["position_rmse_m"]),
            "horizontal_rmse_m": float(r["horizontal_rmse_m"]),
            "vertical_rmse_m": float(r["vertical_rmse_m"]),
            "velocity_rmse_mps": float(r["velocity_rmse_mps"]),
            "p95_position_error_m": float(r["p95_position_error_m"]),
            "availability": float(r["availability"]),
            "final_logdet": float(r["accumulated_logdet"][-1]),
            "final_lambda_min": float(r["lambda_min"][-1]),
            "observer_effort": float(r["observer_effort"]),
            "spoofer_effort": float(r["spoofer_effort"]),
            "min_range_m": float(r["min_range_m"]),
            "iterations": float(r["iterations"]),
            "converged": bool(r["converged"]),
            "solve_time_s": float(r["solve_time_s"]),
        }
        rows.append(row)
        print(row)

    (OUT / "data").mkdir(parents=True, exist_ok=True)
    path = OUT / "data" / "four_case_summary.csv"
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print("\n" + "=" * 154)
    print(
        f"{'Case':<22}{'RMSE [m]':>12}{'H [m]':>10}{'V [m]':>10}{'Vel [m/s]':>12}"
        f"{'P95 [m]':>12}{'Avail':>9}{'logdet':>12}{'lambda_min':>14}{'ObsEff':>11}{'SpfEff':>11}{'Conv':>8}"
    )
    print("-" * 154)
    for r in rows:
        print(
            f"{r['case']:<22}{r['position_rmse_m']:>12.2f}{r['horizontal_rmse_m']:>10.2f}{r['vertical_rmse_m']:>10.2f}"
            f"{r['velocity_rmse_mps']:>12.3f}{r['p95_position_error_m']:>12.2f}{100*r['availability']:>8.1f}%"
            f"{r['final_logdet']:>12.3f}{r['final_lambda_min']:>14.3e}{r['observer_effort']:>11.1f}"
            f"{r['spoofer_effort']:>11.1f}{str(r['converged']):>8}"
        )
    print(f"\nSaved summary: {path}")
    print("NOTE: These localization metrics are from ONE reproducible noise realization, not Monte Carlo statistics.")


if __name__ == "__main__":
    main()

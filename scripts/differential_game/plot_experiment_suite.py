from __future__ import annotations

from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / "results" / "doppler" / "differential_game"
FIG = BASE / "figures"
FIG.mkdir(parents=True, exist_ok=True)
CASES = [
    ("random_random", "Random / Random"),
    ("optimal_observers", "Optimal Obs. / Random"),
    ("optimal_spoofer", "Random / Evasive"),
    ("zero_sum", "Zero-Sum"),
]

plt.rcParams.update({
    "figure.figsize": (6.2, 4.2),
    "font.size": 12,
    "axes.titlesize": 14,
    "axes.labelsize": 12,
    "legend.fontsize": 9,
    "lines.linewidth": 2.0,
})


def load():
    return {n: np.load(BASE / "runs" / n / "trajectory.npz") for n, _ in CASES}


def save(fig, name):
    fig.tight_layout()
    fig.savefig(FIG / f"{name}.png", dpi=300, bbox_inches="tight")
    fig.savefig(FIG / f"{name}.pdf", bbox_inches="tight")
    plt.close(fig)


def main():
    D = load()

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.plot(D[n]["time"], D[n]["accumulated_logdet"], label=l)
    ax.set(title="Accumulated Doppler Information", xlabel="Time [s]", ylabel=r"$\log\det J$")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_logdet")

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.semilogy(D[n]["time"], np.maximum(D[n]["lambda_min"], 1e-12), label=l)
    ax.set(title="Weakest Information Direction", xlabel="Time [s]", ylabel=r"$\lambda_{\min}(J)$")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_lambda_min")

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.plot(D[n]["time"], D[n]["position_error_m"], label=l)
    ax.set(title="Spoofer Localization Error", xlabel="Time [s]", ylabel="3-D position error [m]")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_position_error_vs_time")

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.plot(D[n]["time"], D[n]["horizontal_error_m"], label=f"{l} — horizontal")
    ax.set(title="Horizontal Localization Error", xlabel="Time [s]", ylabel="Horizontal error [m]")
    ax.grid(alpha=.25); ax.legend(frameon=False, fontsize=8)
    save(fig, "four_case_horizontal_error_vs_time")

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.plot(D[n]["time"], D[n]["vertical_error_m"], label=l)
    ax.set(title="Vertical Localization Error", xlabel="Time [s]", ylabel="Vertical error [m]")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_vertical_error_vs_time")

    fig, ax = plt.subplots()
    for n, l in CASES:
        ax.plot(D[n]["time"], D[n]["velocity_error_mps"], label=l)
    ax.set(title="Spoofer Velocity Estimation Error", xlabel="Time [s]", ylabel="Velocity error [m/s]")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_velocity_error_vs_time")

    fig = plt.figure(figsize=(8.0, 5.5))
    ax = fig.add_subplot(111, projection="3d")
    for n, l in CASES:
        P = D[n]["observer_positions"]
        for i in range(3):
            ax.plot(P[:, i, 0], P[:, i, 1], P[:, i, 2], alpha=.65, label=l if i == 0 else None)
    S = D["zero_sum"]["spoofer_positions"]
    ax.plot(S[:, 0], S[:, 1], S[:, 2], linewidth=3, label="Spoofer (zero-sum)")
    ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", title="Four-Case Observer Trajectories")
    ax.view_init(25, -55); ax.legend(frameon=False, fontsize=8)
    save(fig, "four_case_3d_trajectories")

    for n, l in CASES:
        fig = plt.figure(figsize=(7.2, 5.2))
        ax = fig.add_subplot(111, projection="3d")
        true = D[n]["spoofer_positions"]
        est = D[n]["spoofer_position_estimate"]
        valid = D[n]["estimation_valid"].astype(bool)
        ax.plot(true[:, 0], true[:, 1], true[:, 2], linewidth=2.8, label="True spoofer")
        if np.any(valid):
            ax.plot(est[valid, 0], est[valid, 1], est[valid, 2], "--", linewidth=2.0, label="Estimated spoofer")
        ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", title=f"True vs Estimated Spoofer — {l}")
        ax.view_init(25, -55); ax.legend(frameon=False)
        save(fig, f"{n}_true_vs_estimated")

    fig, ax = plt.subplots()
    for n, l in CASES:
        U = D[n]["observer_controls"]
        effort = np.sum(U ** 2, axis=(1, 2))
        ax.plot(D[n]["time"][:-1], effort, label=l)
    ax.set(title="Observer Maneuvering Effort", xlabel="Time [s]", ylabel=r"$\sum_i\|a_i\|^2$")
    ax.grid(alpha=.25); ax.legend(frameon=False)
    save(fig, "four_case_observer_effort")

    print(f"Figures saved to {FIG}")


if __name__ == "__main__":
    main()

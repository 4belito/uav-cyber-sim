from __future__ import annotations

from pathlib import Path
import shutil
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BASE = ROOT / "results" / "doppler" / "differential_game"
OUT = BASE / "animations"
OUT.mkdir(parents=True, exist_ok=True)
CASES = [
    ("random_random", "Random Observers / Random Spoofer"),
    ("optimal_observers", "Information-Aware Observers / Random Spoofer"),
    ("optimal_spoofer", "Random Observers / Evasive Spoofer"),
    ("zero_sum", "Zero-Sum Differential Game"),
]


def make(name, label):
    D = np.load(BASE / "runs" / name / "trajectory.npz")
    t = D["time"]
    P = D["observer_positions"]
    S = D["spoofer_positions"]
    E = D["spoofer_position_estimate"]
    valid = D["estimation_valid"].astype(bool)
    L = D["accumulated_logdet"]
    err = D["position_error_m"]

    fig = plt.figure(figsize=(12.8, 7.2))
    ax = fig.add_axes([.04, .13, .57, .78], projection="3d")
    ai = fig.add_axes([.68, .57, .28, .28])
    ae = fig.add_axes([.68, .16, .28, .28])

    finite_est = E[np.all(np.isfinite(E), axis=1)]
    chunks = [P.reshape(-1, 3), S]
    if len(finite_est):
        chunks.append(finite_est)
    allp = np.concatenate(chunks)
    m = 30.0
    ax.set_xlim(allp[:, 0].min() - m, allp[:, 0].max() + m)
    ax.set_ylim(allp[:, 1].min() - m, allp[:, 1].max() + m)
    ax.set_zlim(max(0.0, allp[:, 2].min() - m), allp[:, 2].max() + m)
    ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", title=label)
    ax.view_init(25, -55)

    lines, pts, los = [], [], []
    for i in range(3):
        ln, = ax.plot([], [], [], lw=2, label=f"Observer {i+1}")
        pt, = ax.plot([], [], [], marker="o", ls="None", ms=7)
        ll, = ax.plot([], [], [], "--", alpha=.3)
        lines.append(ln); pts.append(pt); los.append(ll)

    true_line, = ax.plot([], [], [], lw=2.8, label="True spoofer")
    true_pt, = ax.plot([], [], [], marker="*", ls="None", ms=14)
    est_line, = ax.plot([], [], [], "--", lw=2.0, label="Estimated spoofer")
    est_pt, = ax.plot([], [], [], marker="x", ls="None", ms=9, mew=2)
    error_vector, = ax.plot([], [], [], ":", lw=1.5, alpha=.8, label="Estimation error")
    ax.legend(frameon=False, fontsize=8)

    ai.set_xlim(t[0], t[-1])
    finite_L = L[np.isfinite(L)]
    ai.set_ylim(finite_L.min() - 2, finite_L.max() + 2)
    ai.set(title="Accumulated Doppler Information", xlabel="Time [s]", ylabel=r"$\log\det J$")
    ai.grid(alpha=.25)
    info_line, = ai.plot([], [], lw=2)

    ae.set_xlim(t[0], t[-1])
    finite_err = err[np.isfinite(err)]
    ymax = max(10.0, 1.1 * finite_err.max()) if finite_err.size else 10.0
    ae.set_ylim(0.0, ymax)
    ae.set(title="Spoofer Position Estimation Error", xlabel="Time [s]", ylabel="3-D error [m]")
    ae.grid(alpha=.25)
    error_line, = ae.plot([], [], lw=2)

    txt = fig.text(.5, .96, "", ha="center", fontsize=14)
    step = max(1, int(round(.5 / (t[1] - t[0]))))
    frames = np.arange(0, len(t), step)
    if frames[-1] != len(t) - 1:
        frames = np.append(frames, len(t) - 1)

    def update(j):
        k = int(frames[j])
        s = S[k]
        for i in range(3):
            q = P[:k+1, i]
            lines[i].set_data(q[:, 0], q[:, 1]); lines[i].set_3d_properties(q[:, 2])
            c = P[k, i]
            pts[i].set_data([c[0]], [c[1]]); pts[i].set_3d_properties([c[2]])
            los[i].set_data([c[0], s[0]], [c[1], s[1]]); los[i].set_3d_properties([c[2], s[2]])

        q = S[:k+1]
        true_line.set_data(q[:, 0], q[:, 1]); true_line.set_3d_properties(q[:, 2])
        true_pt.set_data([s[0]], [s[1]]); true_pt.set_3d_properties([s[2]])

        valid_hist = valid[:k+1]
        if np.any(valid_hist):
            qe = E[:k+1][valid_hist]
            est_line.set_data(qe[:, 0], qe[:, 1]); est_line.set_3d_properties(qe[:, 2])
        else:
            est_line.set_data([], []); est_line.set_3d_properties([])

        if valid[k]:
            e = E[k]
            est_pt.set_data([e[0]], [e[1]]); est_pt.set_3d_properties([e[2]])
            error_vector.set_data([s[0], e[0]], [s[1], e[1]])
            error_vector.set_3d_properties([s[2], e[2]])
        else:
            est_pt.set_data([], []); est_pt.set_3d_properties([])
            error_vector.set_data([], []); error_vector.set_3d_properties([])

        info_line.set_data(t[:k+1], L[:k+1])
        error_line.set_data(t[:k+1], err[:k+1])
        err_text = f" | error: {err[k]:.1f} m" if np.isfinite(err[k]) else " | estimator warming up"
        txt.set_text(f"Mission time: {t[k]:.1f} s{err_text}")
        return lines + pts + los + [true_line, true_pt, est_line, est_pt, error_vector, info_line, error_line, txt]

    anim = FuncAnimation(fig, update, frames=len(frames), interval=100, blit=False)
    writer = FFMpegWriter(fps=10, codec="libx264", bitrate=5500, extra_args=["-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    anim.save(OUT / f"{name}.mp4", writer=writer, dpi=150)
    plt.close(fig)


def main():
    if shutil.which("ffmpeg") is None:
        raise RuntimeError("ffmpeg not found on PATH")
    for n, l in CASES:
        print(f"Animating {l}...")
        make(n, l)
    print(f"Animations saved to {OUT}")


if __name__ == "__main__":
    main()

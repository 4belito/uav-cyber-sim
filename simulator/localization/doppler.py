"""
Doppler UKF: track a Remote ID transmitter from observers' Doppler reports.

Ported from `rid_localization` (`differential_game/ukf_doppler.py`). The state
is the transmitter's 3-D position and velocity `[p, v]` under a constant-velocity
model with white-acceleration process noise. Each update uses the one-way Doppler
shift every observer measured on the same beacon:

    f_D,i = -((v - v_i) · e_i) / λ,    e_i = (p - p_i) / |p - p_i|

It is an unscented Kalman filter (sigma points with `alpha`, `beta`, `kappa`; a
Cholesky root with an eigen-decomposition fallback; covariances kept symmetric
positive-definite). An innovation whose normalized squared size (NIS) exceeds
`nis_gate` is rejected and the prediction kept.

`DopplerUKF` is a `BeaconEstimator` for `RIDLocalizer`: one filter per
transmitter, stepped once per beacon heard by at least `min_observers`.
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, TypedDict

import numpy as np

from simulator.helpers.coordinates import ENU
from simulator.helpers.math import project_psd
from simulator.localization.estimate import RIDEstimate, as_position_covariance

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

    from simulator.entities.radio import RadioModel
    from simulator.localization.estimate import Reception


class UKFSettingsDict(TypedDict):
    """JSON form of `UKFSettings`, for the GCS config."""

    measurement_std_hz: float
    velocity_std_mps: float
    process_accel_std_mps2: float
    initial_position_std_m: float
    initial_velocity_std_mps: float
    initial_offset_m: list[float]
    alpha: float
    beta: float
    kappa: float
    nis_gate: float | None
    covariance_eps: float
    range_eps_m: float
    min_observers: int


@dataclass(frozen=True)
class UKFSettings:
    """
    What the GCS's Doppler UKF assumes (defaults: `rid_localization`'s suite).

    - `measurement_std_hz` — assumed Doppler sensor noise.
    - `velocity_std_mps` — assumed error of the relative velocity behind each
      measurement: observers' telemetry is sampled at slightly different times
      than the beacons, and copters jitter. Adds `(σ_v / λ)²` to the filter's
      `R`. 0 (default) is rid_localization's perfect knowledge; real SITL copters
      need ~0.15 m/s. It is absolute: `scaled` leaves it unchanged.
    - `process_accel_std_mps2` — white-acceleration process noise.
    - `initial_position_std_m` / `initial_velocity_std_mps` — prior std-devs.
    - `initial_offset_m` — the prior mean is the observers' centroid plus this
      offset (velocity 0): the filter does *not* use the claimed RID position.
    - `alpha`, `beta`, `kappa` — unscented transform parameters.
    - `nis_gate` — reject updates whose NIS exceeds it (χ² 3 dof, 99.9%);
      `None` disables the gate.
    - `min_observers` — reports of one beacon needed before an update.
    """

    measurement_std_hz: float = 1.0
    velocity_std_mps: float = 0.0
    process_accel_std_mps2: float = 1.5
    initial_position_std_m: float = 300.0
    initial_velocity_std_mps: float = 10.0
    initial_offset_m: ENU = field(default_factory=lambda: ENU(80.0, -60.0, 40.0))
    alpha: float = 0.3
    beta: float = 2.0
    kappa: float = 0.0
    nis_gate: float | None = 16.27
    covariance_eps: float = 1.0e-9
    range_eps_m: float = 1.0e-6
    min_observers: int = 3

    def scaled(self, factor: float) -> UKFSettings:
        """
        Return the settings for a scenario scaled by `factor` in space, same time.

        Lengths, speeds, accelerations and Doppler shifts all scale by `factor`.
        """
        return UKFSettings(
            measurement_std_hz=self.measurement_std_hz * factor,
            velocity_std_mps=self.velocity_std_mps,
            process_accel_std_mps2=self.process_accel_std_mps2 * factor,
            initial_position_std_m=self.initial_position_std_m * factor,
            initial_velocity_std_mps=self.initial_velocity_std_mps * factor,
            initial_offset_m=self.initial_offset_m.scale(factor),
            alpha=self.alpha,
            beta=self.beta,
            kappa=self.kappa,
            nis_gate=self.nis_gate,
            covariance_eps=self.covariance_eps,
            range_eps_m=self.range_eps_m,
            min_observers=self.min_observers,
        )

    def to_dict(self) -> UKFSettingsDict:
        """Serialize for the GCS config JSON."""
        return {
            "measurement_std_hz": self.measurement_std_hz,
            "velocity_std_mps": self.velocity_std_mps,
            "process_accel_std_mps2": self.process_accel_std_mps2,
            "initial_position_std_m": self.initial_position_std_m,
            "initial_velocity_std_mps": self.initial_velocity_std_mps,
            "initial_offset_m": list(self.initial_offset_m),
            "alpha": self.alpha,
            "beta": self.beta,
            "kappa": self.kappa,
            "nis_gate": self.nis_gate,
            "covariance_eps": self.covariance_eps,
            "range_eps_m": self.range_eps_m,
            "min_observers": self.min_observers,
        }

    @classmethod
    def from_dict(cls, d: UKFSettingsDict) -> UKFSettings:
        """Rebuild from `to_dict` output."""
        return cls(
            measurement_std_hz=d["measurement_std_hz"],
            velocity_std_mps=d["velocity_std_mps"],
            process_accel_std_mps2=d["process_accel_std_mps2"],
            initial_position_std_m=d["initial_position_std_m"],
            initial_velocity_std_mps=d["initial_velocity_std_mps"],
            initial_offset_m=ENU(*d["initial_offset_m"]),
            alpha=d["alpha"],
            beta=d["beta"],
            kappa=d["kappa"],
            nis_gate=d["nis_gate"],
            covariance_eps=d["covariance_eps"],
            range_eps_m=d["range_eps_m"],
            min_observers=d["min_observers"],
        )


@dataclass
class _Track:
    """One transmitter's filter: mean `[p, v]`, covariance, last update time."""

    mean: NDArray[np.float64]
    cov: NDArray[np.float64]
    t: float


class DopplerFilter:
    """The unscented Kalman filter math (stateless; tracks are passed in)."""

    def __init__(self, settings: UKFSettings, wavelength_m: float) -> None:
        self.s = settings
        self.wavelength_m = wavelength_m
        n = 6
        self._lam = settings.alpha**2 * (n + settings.kappa) - n
        scale = n + self._lam
        self._wm: NDArray[np.float64] = np.full(2 * n + 1, 1.0 / (2.0 * scale))
        self._wc: NDArray[np.float64] = self._wm.copy()
        self._wm[0] = self._lam / scale
        self._wc[0] = self._lam / scale + (1.0 - settings.alpha**2 + settings.beta)

    def initial(self, centroid: ENU, t: float) -> _Track:
        """Prior at `t`: the observers' centroid plus the offset, at rest."""
        s = self.s
        mean = np.array([*(centroid.to_abs(s.initial_offset_m)), 0.0, 0.0, 0.0])
        cov = np.diag(
            [s.initial_position_std_m**2] * 3 + [s.initial_velocity_std_mps**2] * 3
        )
        return _Track(mean=mean, cov=cov.astype(np.float64), t=t)

    def sigma_points(
        self, mean: NDArray[np.float64], cov: NDArray[np.float64]
    ) -> NDArray[np.float64]:
        """`2n+1` sigma points around `mean`."""
        n = len(mean)
        scale = n + self._lam
        cov = project_psd(cov, self.s.covariance_eps)
        try:
            root = np.linalg.cholesky(scale * (cov + self.s.covariance_eps * np.eye(n)))
        except np.linalg.LinAlgError:
            w, v = np.linalg.eigh(cov)
            root = (
                math.sqrt(scale)
                * v
                @ np.diag(np.sqrt(np.maximum(w, self.s.covariance_eps)))
            )
        return np.vstack([mean, mean + root.T, mean - root.T])

    def predict(self, track: _Track, dt: float) -> None:
        """Propagate `track` by `dt` under constant velocity."""
        f = np.eye(6)
        f[:3, 3:] = dt * np.eye(3)
        q = np.zeros((6, 6))
        sa2 = self.s.process_accel_std_mps2**2
        for p in range(3):
            v = p + 3
            q[p, p] = 0.25 * dt**4 * sa2
            q[p, v] = q[v, p] = 0.5 * dt**3 * sa2
            q[v, v] = dt**2 * sa2
        pts = self.sigma_points(track.mean, track.cov) @ f.T
        mean = self._wm @ pts
        d = pts - mean
        track.mean = mean
        track.cov = project_psd(
            q + (self._wc[:, None] * d).T @ d, self.s.covariance_eps
        )

    def measure(
        self,
        states: NDArray[np.float64],
        obs_pos: NDArray[np.float64],
        obs_vel: NDArray[np.float64],
    ) -> NDArray[np.float64]:
        """Doppler shift (Hz) at each observer, for each state row `[p, v]`."""
        rel = states[:, None, :3] - obs_pos[None, :, :]
        dist = np.maximum(np.linalg.norm(rel, axis=2), self.s.range_eps_m)
        los = rel / dist[:, :, None]
        rv = states[:, None, 3:] - obs_vel[None, :, :]
        z: NDArray[np.float64] = -np.sum(rv * los, axis=2) / self.wavelength_m
        return z

    def update(
        self,
        track: _Track,
        z: NDArray[np.float64],
        obs_pos: NDArray[np.float64],
        obs_vel: NDArray[np.float64],
    ) -> bool:
        """Fuse one beacon's Doppler shifts; return whether the gate accepted it."""
        pts = self.sigma_points(track.mean, track.cov)
        zp = self.measure(pts, obs_pos, obs_vel)
        z_hat = self._wm @ zp
        dz = zp - z_hat
        dx = pts - track.mean
        var = (
            self.s.measurement_std_hz**2
            + (self.s.velocity_std_mps / self.wavelength_m) ** 2
        )
        r = var * np.eye(len(z))
        s_cov = project_psd(r + (self._wc[:, None] * dz).T @ dz, self.s.covariance_eps)
        cross = (self._wc[:, None] * dx).T @ dz
        nu = z - z_hat
        try:
            s_inv = np.linalg.inv(s_cov)
        except np.linalg.LinAlgError:
            s_inv = np.linalg.pinv(s_cov)
        nis = float(nu @ s_inv @ nu)
        if self.s.nis_gate is not None and nis > self.s.nis_gate:
            return False
        gain = cross @ s_inv
        track.mean = track.mean + gain @ nu
        track.cov = project_psd(
            track.cov - gain @ s_cov @ gain.T, self.s.covariance_eps
        )
        return True


class DopplerUKF:
    """
    `BeaconEstimator` tracking each transmitter with a Doppler UKF.

    The first beacon of a transmitter (heard by `min_observers`) creates its
    filter at the observers' centroid plus `initial_offset_m`; every later beacon
    predicts to its time and fuses the observers' Doppler shifts. `radio` is the
    GCS's belief about the channel (its carrier frequency sets `λ`).

    `active=False` makes it ignore beacons until `start()`: rid_localization's
    game starts its UKF when the game starts, with every vehicle moving, rather
    than through takeoff, when all Doppler shifts are ~0 and position is
    unobservable.
    """

    def __init__(
        self, radio: RadioModel, settings: UKFSettings, active: bool = True
    ) -> None:
        self.settings = settings
        self.active = active
        self.min_observers = settings.min_observers
        self._filter = DopplerFilter(settings, radio.wavelength_m)
        self._tracks: dict[int, _Track] = {}
        self._latest: dict[int, tuple[ENU, ENU]] = {}
        self._lock = threading.Lock()

    def estimate(
        self, tx_sysid: int, t: float, receptions: Sequence[Reception]
    ) -> RIDEstimate | None:
        """Step `tx_sysid`'s filter with one beacon's receptions."""
        obs_pos = np.array([r.pos for r in receptions], dtype=np.float64)
        obs_vel = np.array([r.vel for r in receptions], dtype=np.float64)
        z = np.array([r.doppler_hz for r in receptions], dtype=np.float64)
        with self._lock:  # `start` may reset the tracks from another thread
            if not self.active:
                return None
            track = self._tracks.get(tx_sysid)
            if track is None:
                centroid = ENU(*obs_pos.mean(axis=0).tolist())
                track = self._tracks[tx_sysid] = self._filter.initial(centroid, t)
            elif t > track.t:
                self._filter.predict(track, t - track.t)
                track.t = t
            self._filter.update(track, z, obs_pos, obs_vel)
            pos = ENU(*track.mean[:3].tolist())
            self._latest[tx_sysid] = (pos, ENU(*track.mean[3:].tolist()))
            position_covariance = as_position_covariance(track.cov[:3, :3].tolist())
            std = math.sqrt(float(np.trace(track.cov[:3, :3])))
        return RIDEstimate(
            t=t,
            tx_sysid=tx_sysid,
            enu=pos,
            std_m=std,
            position_covariance_m2=position_covariance,
        )

    def start(self) -> None:
        """Start (or restart) tracking: forget all tracks and accept beacons."""
        with self._lock:
            self._tracks.clear()
            self._latest.clear()
            self.active = True

    def latest(self, tx_sysid: int) -> tuple[ENU, ENU] | None:
        """Return the transmitter's latest estimated (position, velocity), if any."""
        with self._lock:
            return self._latest.get(tx_sysid)

    def latest_covariance(self, tx_sysid: int) -> NDArray[np.float64] | None:
        """Return a copy of the transmitter's current `[p, v]` covariance, if any."""
        with self._lock:
            track = self._tracks.get(tx_sysid)
            return None if track is None else track.cov.copy()

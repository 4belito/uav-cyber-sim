from __future__ import annotations

from dataclasses import dataclass
import numpy as np

C_LIGHT = 299_792_458.0
N_OBSERVERS = 3
STATE_DIM_PER_VEHICLE = 6
JOINT_STATE_DIM = 24
OBSERVER_CONTROL_DIM = 9
SPOOFER_CONTROL_DIM = 3


@dataclass
class GameParameters:
    dt: float = 0.5
    carrier_frequency_hz: float = 2.437e9
    doppler_noise_std_hz: float = 1.0
    fim_regularization: float = 1.0e-6
    observer_accel_max: float = 2.0
    spoofer_accel_max: float = 2.0
    observer_speed_max: float = 15.0
    spoofer_speed_max: float = 15.0
    gamma_observer: float = 2.0e-3
    gamma_spoofer: float = 2.0e-3
    information_scale: float = 1.0
    state_fd_step: float = 1.0e-2

    @property
    def wavelength_m(self) -> float:
        return C_LIGHT / self.carrier_frequency_hz


def initial_joint_state() -> np.ndarray:
    observer_positions = np.array([
        [220.0,   0.0, 120.0],
        [-110.0, 190.0, 140.0],
        [-110.0,-190.0, 100.0],
    ], dtype=float)
    observer_velocities = np.array([
        [0.0,  8.0, 0.0],
        [-6.9,-4.0, 0.0],
        [6.9, -4.0, 0.0],
    ], dtype=float)
    spoofer_position = np.array([0.0, 0.0, 80.0], dtype=float)
    spoofer_velocity = np.array([5.0, 2.0, 0.2], dtype=float)

    x = np.zeros(JOINT_STATE_DIM, dtype=float)
    for i in range(N_OBSERVERS):
        b = 6 * i
        x[b:b+3] = observer_positions[i]
        x[b+3:b+6] = observer_velocities[i]
    x[18:21] = spoofer_position
    x[21:24] = spoofer_velocity
    return x


def split_joint_state(x: np.ndarray):
    x = np.asarray(x, dtype=float)
    obs_p = np.zeros((N_OBSERVERS, 3), dtype=float)
    obs_v = np.zeros((N_OBSERVERS, 3), dtype=float)
    for i in range(N_OBSERVERS):
        b = 6 * i
        obs_p[i] = x[b:b+3]
        obs_v[i] = x[b+3:b+6]
    return obs_p, obs_v, x[18:21].copy(), x[21:24].copy()


def pack_observer_controls(u: np.ndarray) -> np.ndarray:
    u = np.asarray(u, dtype=float)
    if u.shape == (9,):
        return u.reshape(3, 3)
    if u.shape == (3, 3):
        return u
    raise ValueError(f"Observer control must be (9,) or (3,3), got {u.shape}")


def clip_norm(v: np.ndarray, limit: float) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    if n <= limit or n <= 1e-12:
        return v.copy()
    return v * (limit / n)


def clip_observer_control(u: np.ndarray, parameters: GameParameters) -> np.ndarray:
    U = pack_observer_controls(u).copy()
    for i in range(3):
        U[i] = clip_norm(U[i], parameters.observer_accel_max)
    return U.reshape(-1)


def clip_spoofer_control(u: np.ndarray, parameters: GameParameters) -> np.ndarray:
    return clip_norm(np.asarray(u, dtype=float), parameters.spoofer_accel_max)


def continuous_dynamics(x: np.ndarray, u_o: np.ndarray, u_s: np.ndarray) -> np.ndarray:
    x = np.asarray(x, dtype=float)
    Uo = pack_observer_controls(u_o)
    us = np.asarray(u_s, dtype=float)
    dx = np.zeros_like(x)
    for i in range(3):
        b = 6 * i
        dx[b:b+3] = x[b+3:b+6]
        dx[b+3:b+6] = Uo[i]
    dx[18:21] = x[21:24]
    dx[21:24] = us
    return dx


def step_dynamics(x: np.ndarray, u_o: np.ndarray, u_s: np.ndarray, parameters: GameParameters) -> np.ndarray:
    dt = parameters.dt
    Uo = pack_observer_controls(clip_observer_control(u_o, parameters))
    us = clip_spoofer_control(u_s, parameters)
    xn = np.asarray(x, dtype=float).copy()

    for i in range(3):
        b = 6 * i
        p = x[b:b+3]
        v = x[b+3:b+6]
        a = Uo[i]
        xn[b:b+3] = p + v * dt + 0.5 * a * dt * dt
        xn[b+3:b+6] = clip_norm(v + a * dt, parameters.observer_speed_max)

    p = x[18:21]
    v = x[21:24]
    xn[18:21] = p + v * dt + 0.5 * us * dt * dt
    xn[21:24] = clip_norm(v + us * dt, parameters.spoofer_speed_max)
    return xn


def rollout_joint_dynamics(x0: np.ndarray, observer_controls: np.ndarray, spoofer_controls: np.ndarray, parameters: GameParameters) -> np.ndarray:
    Uo = np.asarray(observer_controls, dtype=float)
    Us = np.asarray(spoofer_controls, dtype=float)
    if Uo.ndim == 3:
        Uo = Uo.reshape(Uo.shape[0], 9)
    if Uo.shape[0] != Us.shape[0]:
        raise ValueError("Observer and spoofer control horizons differ")
    X = np.zeros((Uo.shape[0] + 1, JOINT_STATE_DIM), dtype=float)
    X[0] = np.asarray(x0, dtype=float)
    for k in range(Uo.shape[0]):
        X[k+1] = step_dynamics(X[k], Uo[k], Us[k], parameters)
    return X


def doppler_measurement(x: np.ndarray, observer_index: int, parameters: GameParameters) -> float:
    obs_p, obs_v, ps, vs = split_joint_state(x)
    r = ps - obs_p[observer_index]
    rho = float(np.linalg.norm(r))
    if rho < 1e-8:
        rho = 1e-8
    e = r / rho
    q = vs - obs_v[observer_index]
    return float(-(1.0 / parameters.wavelength_m) * np.dot(q, e))


def doppler_target_jacobian(x: np.ndarray, observer_index: int, parameters: GameParameters) -> np.ndarray:
    obs_p, obs_v, ps, vs = split_joint_state(x)
    r = ps - obs_p[observer_index]
    rho = float(np.linalg.norm(r))
    if rho < 1e-8:
        rho = 1e-8
    e = r / rho
    q = vs - obs_v[observer_index]
    projection = np.eye(3) - np.outer(e, e)
    dh_dp = -(1.0 / parameters.wavelength_m) * (projection @ q) / rho
    dh_dv = -(1.0 / parameters.wavelength_m) * e
    return np.concatenate([dh_dp, dh_dv])[None, :]


def instantaneous_fim(x: np.ndarray, parameters: GameParameters) -> np.ndarray:
    J = np.zeros((6, 6), dtype=float)
    inv_var = 1.0 / max(parameters.doppler_noise_std_hz ** 2, 1e-12)
    for i in range(3):
        H = doppler_target_jacobian(x, i, parameters)
        J += inv_var * (H.T @ H)
    return J


def information_score(x: np.ndarray, parameters: GameParameters) -> float:
    J = instantaneous_fim(x, parameters)
    sign, value = np.linalg.slogdet(J + parameters.fim_regularization * np.eye(6))
    if sign <= 0:
        return -1e6
    return float(value)


def stage_cost(x: np.ndarray, u_o: np.ndarray, u_s: np.ndarray, parameters: GameParameters) -> float:
    info = information_score(x, parameters)
    Uo = pack_observer_controls(u_o)
    us = np.asarray(u_s, dtype=float)
    return float(
        -parameters.information_scale * info
        + parameters.gamma_observer * np.sum(Uo * Uo)
        - parameters.gamma_spoofer * np.sum(us * us)
    )


def accumulated_information_history(states: np.ndarray, parameters: GameParameters) -> dict:
    X = np.asarray(states, dtype=float)
    J = parameters.fim_regularization * np.eye(6)
    fim_hist = np.zeros((X.shape[0], 6, 6), dtype=float)
    logdet = np.zeros(X.shape[0], dtype=float)
    lambda_min = np.zeros(X.shape[0], dtype=float)
    instant_logdet = np.zeros(X.shape[0], dtype=float)

    for k in range(X.shape[0]):
        I = instantaneous_fim(X[k], parameters)
        sign_i, ld_i = np.linalg.slogdet(I + parameters.fim_regularization * np.eye(6))
        instant_logdet[k] = ld_i if sign_i > 0 else np.nan
        if k > 0:
            J = J + I * parameters.dt
        fim_hist[k] = J
        eig = np.linalg.eigvalsh(0.5 * (J + J.T))
        lambda_min[k] = float(eig[0])
        sign, ld = np.linalg.slogdet(J)
        logdet[k] = ld if sign > 0 else np.nan

    return {
        "fim_history": fim_hist,
        "logdet": logdet,
        "lambda_min": lambda_min,
        "instantaneous_logdet": instant_logdet,
    }


def control_effort(controls: np.ndarray, dt: float) -> float:
    U = np.asarray(controls, dtype=float)
    return float(np.sum(U * U) * dt)


def minimum_observer_spoofer_range(states: np.ndarray) -> float:
    X = np.asarray(states, dtype=float)
    best = np.inf
    for x in X:
        obs_p, _, ps, _ = split_joint_state(x)
        best = min(best, float(np.min(np.linalg.norm(obs_p - ps[None, :], axis=1))))
    return float(best)

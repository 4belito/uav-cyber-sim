from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from .game_model import (
    GameParameters,
    JOINT_STATE_DIM,
    OBSERVER_CONTROL_DIM,
    SPOOFER_CONTROL_DIM,
    clip_observer_control,
    clip_spoofer_control,
    rollout_joint_dynamics,
    stage_cost,
)


@dataclass
class SolverResult:
    states: np.ndarray
    observer_controls: np.ndarray
    spoofer_controls: np.ndarray
    iterations: int
    converged: bool
    objective_history: np.ndarray
    max_update_history: np.ndarray


def _trajectory_objective(X, Uo, Us, p):
    total = 0.0
    for k in range(Uo.shape[0]):
        total += p.dt * stage_cost(X[k], Uo[k], Us[k], p)
    return float(total)


def _state_cost_derivatives(x, uo, us, p):
    n = JOINT_STATE_DIM
    eps = p.state_fd_step
    g = np.zeros(n)
    H = np.zeros((n, n))
    f0 = stage_cost(x, uo, us, p)

    # Diagonal second derivatives + full gradient. This Gauss/Newton-like
    # approximation is deliberately regularized for robustness.
    for i in range(n):
        h = eps * max(1.0, abs(x[i]))
        xp = x.copy(); xp[i] += h
        xm = x.copy(); xm[i] -= h
        fp = stage_cost(xp, uo, us, p)
        fm = stage_cost(xm, uo, us, p)
        g[i] = (fp - fm) / (2.0 * h)
        H[i, i] = max((fp - 2.0 * f0 + fm) / (h * h), 1e-6)
    return g, H


def _linear_matrices(p: GameParameters):
    dt = p.dt
    A = np.eye(24)
    for vehicle in range(4):
        b = 6 * vehicle
        A[b:b+3, b+3:b+6] = dt * np.eye(3)

    Bo = np.zeros((24, 9))
    for i in range(3):
        b = 6 * i
        c = 3 * i
        Bo[b:b+3, c:c+3] = 0.5 * dt * dt * np.eye(3)
        Bo[b+3:b+6, c:c+3] = dt * np.eye(3)

    Bs = np.zeros((24, 3))
    Bs[18:21, :] = 0.5 * dt * dt * np.eye(3)
    Bs[21:24, :] = dt * np.eye(3)
    return A, Bo, Bs


def _backward_local_game(X, Uo, Us, p, optimize_observer=True, optimize_spoofer=True):
    N = Uo.shape[0]
    A, Bo, Bs = _linear_matrices(p)
    P = np.zeros((24, 24))
    s = np.zeros(24)
    k_o = np.zeros((N, 9))
    K_o = np.zeros((N, 9, 24))
    k_s = np.zeros((N, 3))
    K_s = np.zeros((N, 3, 24))

    Ro = 2.0 * p.gamma_observer * np.eye(9)
    Rs = 2.0 * p.gamma_spoofer * np.eye(3)
    reg_o = 1e-4 * np.eye(9)
    reg_s = 1e-4 * np.eye(3)

    for k in range(N - 1, -1, -1):
        q, Q = _state_cost_derivatives(X[k], Uo[k], Us[k], p)
        Q = p.dt * Q
        q = p.dt * q

        Qx = q + A.T @ s
        Qxx = Q + A.T @ P @ A
        Quo = p.dt * (2.0 * p.gamma_observer * Uo[k]) + Bo.T @ s
        Qus = p.dt * (-2.0 * p.gamma_spoofer * Us[k]) + Bs.T @ s
        Quouo = p.dt * Ro + Bo.T @ P @ Bo + reg_o
        Qusus = -p.dt * Rs + Bs.T @ P @ Bs - reg_s
        Quox = Bo.T @ P @ A
        Qusx = Bs.T @ P @ A
        Quous = Bo.T @ P @ Bs

        # Solve simultaneous local saddle stationarity system.
        blocks = []
        rhs0 = []
        rhsx = []
        if optimize_observer and optimize_spoofer:
            M = np.block([[Quouo, Quous], [Quous.T, Qusus]])
            rhs0 = -np.concatenate([Quo, Qus])
            rhsx = -np.vstack([Quox, Qusx])
            try:
                sol0 = np.linalg.solve(M, rhs0)
                solx = np.linalg.solve(M, rhsx)
            except np.linalg.LinAlgError:
                sol0 = np.linalg.pinv(M) @ rhs0
                solx = np.linalg.pinv(M) @ rhsx
            k_o[k] = sol0[:9]; k_s[k] = sol0[9:]
            K_o[k] = solx[:9]; K_s[k] = solx[9:]
        elif optimize_observer:
            try:
                k_o[k] = -np.linalg.solve(Quouo, Quo)
                K_o[k] = -np.linalg.solve(Quouo, Quox)
            except np.linalg.LinAlgError:
                k_o[k] = -np.linalg.pinv(Quouo) @ Quo
                K_o[k] = -np.linalg.pinv(Quouo) @ Quox
        elif optimize_spoofer:
            try:
                k_s[k] = -np.linalg.solve(Qusus, Qus)
                K_s[k] = -np.linalg.solve(Qusus, Qusx)
            except np.linalg.LinAlgError:
                k_s[k] = -np.linalg.pinv(Qusus) @ Qus
                K_s[k] = -np.linalg.pinv(Qusus) @ Qusx

        # Approximate value recursion after substituting local policies.
        Ko = K_o[k] if optimize_observer else np.zeros((9, 24))
        Ks = K_s[k] if optimize_spoofer else np.zeros((3, 24))
        ko = k_o[k] if optimize_observer else np.zeros(9)
        ks = k_s[k] if optimize_spoofer else np.zeros(3)
        Acl = A + Bo @ Ko + Bs @ Ks
        affine = Bo @ ko + Bs @ ks
        P = Q + Acl.T @ P @ Acl
        P = 0.5 * (P + P.T) + 1e-8 * np.eye(24)
        s = q + Acl.T @ (s + P @ affine)

    return k_o, K_o, k_s, K_s


def _forward_update(x0, Xnom, Uonom, Usnom, p, ko, Ko, ks, Ks, alpha, optimize_observer, optimize_spoofer):
    N = Uonom.shape[0]
    X = np.zeros_like(Xnom)
    Uo = Uonom.copy()
    Us = Usnom.copy()
    X[0] = x0
    for k in range(N):
        dx = X[k] - Xnom[k]
        if optimize_observer:
            proposal = Uonom[k] + alpha * ko[k] + Ko[k] @ dx
            Uo[k] = clip_observer_control(proposal, p)
        if optimize_spoofer:
            proposal = Usnom[k] + alpha * ks[k] + Ks[k] @ dx
            Us[k] = clip_spoofer_control(proposal, p)
        X[k+1] = rollout_joint_dynamics(X[k], Uo[k:k+1], Us[k:k+1], p)[1]
    return X, Uo, Us


def _solve(x0, initial_observer_controls, initial_spoofer_controls, parameters, max_iterations, step_size, tolerance, optimize_observer, optimize_spoofer):
    Uo = np.asarray(initial_observer_controls, dtype=float)
    if Uo.ndim == 3:
        Uo = Uo.reshape(Uo.shape[0], 9)
    Us = np.asarray(initial_spoofer_controls, dtype=float).copy()
    X = rollout_joint_dynamics(x0, Uo, Us, parameters)
    objective_history = []
    update_history = []
    converged = False

    for iteration in range(max_iterations):
        objective_history.append(_trajectory_objective(X, Uo, Us, parameters))
        ko, Ko, ks, Ks = _backward_local_game(X, Uo, Us, parameters, optimize_observer, optimize_spoofer)
        Xnew, Uonew, Usnew = _forward_update(x0, X, Uo, Us, parameters, ko, Ko, ks, Ks, step_size, optimize_observer, optimize_spoofer)
        delta_o = float(np.max(np.abs(Uonew - Uo))) if optimize_observer else 0.0
        delta_s = float(np.max(np.abs(Usnew - Us))) if optimize_spoofer else 0.0
        max_update = max(delta_o, delta_s)
        update_history.append(max_update)
        X, Uo, Us = Xnew, Uonew, Usnew
        if max_update < tolerance:
            converged = True
            break

    objective_history.append(_trajectory_objective(X, Uo, Us, parameters))
    return SolverResult(
        states=X,
        observer_controls=Uo.reshape(Uo.shape[0], 3, 3),
        spoofer_controls=Us,
        iterations=iteration + 1,
        converged=converged,
        objective_history=np.asarray(objective_history),
        max_update_history=np.asarray(update_history),
    )


def solve_observer_best_response(x0, initial_observer_controls, fixed_spoofer_controls, parameters, max_iterations=18, step_size=0.15, tolerance=1e-3):
    return _solve(x0, initial_observer_controls, fixed_spoofer_controls, parameters, max_iterations, step_size, tolerance, True, False)


def solve_spoofer_best_response(x0, fixed_observer_controls, initial_spoofer_controls, parameters, max_iterations=18, step_size=0.15, tolerance=1e-3):
    return _solve(x0, fixed_observer_controls, initial_spoofer_controls, parameters, max_iterations, step_size, tolerance, False, True)


def solve_zero_sum_game(x0, initial_observer_controls, initial_spoofer_controls, parameters, max_iterations=18, step_size=0.15, tolerance=1e-3):
    return _solve(x0, initial_observer_controls, initial_spoofer_controls, parameters, max_iterations, step_size, tolerance, True, True)

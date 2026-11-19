from __future__ import annotations
from dataclasses import dataclass
import numpy as np
from game_model import step,dynamics_jacobians,running_cost,clip_group_norms

@dataclass
class GameConfig:
    dt: float=0.25
    horizon_s: float=10.0
    fc_hz: float=2.437e9
    sigma_hz: float=1.0
    fim_eps: float=1e-6
    gamma_o: float=2e-3
    gamma_s: float=2e-3
    observer_accel_max: float=2.0
    spoofer_accel_max: float=2.0
    max_iter: int=60
    step_size: float=0.15
    regularization: float=1e-4
    fd_eps_x: float=2e-3
    tol: float=2e-3
    @property
    def N(self): return int(round(self.horizon_s/self.dt))


def rollout(x0,Uo,Us,cfg):
    X=np.zeros((cfg.N+1,24)); X[0]=x0
    for k in range(cfg.N): X[k+1]=step(X[k],Uo[k],Us[k],cfg.dt)
    return X


def total_cost(X,Uo,Us,cfg):
    return float(sum(cfg.dt*running_cost(X[k],Uo[k],Us[k],cfg) for k in range(cfg.N)))


def state_derivatives(x,uo,us,cfg):
    n=24; h=cfg.fd_eps_x
    q=np.zeros(n); Q=np.zeros((n,n)); f0=running_cost(x,uo,us,cfg)
    # diagonal + full symmetric Hessian by central finite differences
    for i in range(n):
        ei=np.zeros(n); ei[i]=h
        fp=running_cost(x+ei,uo,us,cfg); fm=running_cost(x-ei,uo,us,cfg)
        q[i]=(fp-fm)/(2*h); Q[i,i]=(fp-2*f0+fm)/(h*h)
    # Cross terms are expensive; include them because Doppler geometry couples states.
    for i in range(n):
        ei=np.zeros(n); ei[i]=h
        for j in range(i+1,n):
            ej=np.zeros(n); ej[j]=h
            val=(running_cost(x+ei+ej,uo,us,cfg)-running_cost(x+ei-ej,uo,us,cfg)-running_cost(x-ei+ej,uo,us,cfg)+running_cost(x-ei-ej,uo,us,cfg))/(4*h*h)
            Q[i,j]=Q[j,i]=val
    Q=0.5*(Q+Q.T)
    return q,Q


def backward_pass(X,Uo,Us,cfg):
    A,Bo,Bs=dynamics_jacobians(cfg.dt)
    n=24; mo=9; ms=3
    P=np.zeros((n,n)); p=np.zeros(n)
    Ko=np.zeros((cfg.N,mo,n)); Ks=np.zeros((cfg.N,ms,n))
    ao=np.zeros((cfg.N,mo)); ass=np.zeros((cfg.N,ms))
    Ro=2*cfg.gamma_o*cfg.dt*np.eye(mo)
    # Cost contains -gamma_s us^T us, so local Hessian is negative.
    Rss=-2*cfg.gamma_s*cfg.dt*np.eye(ms)
    for k in range(cfg.N-1,-1,-1):
        q,Q=state_derivatives(X[k],Uo[k],Us[k],cfg); q*=cfg.dt; Q*=cfg.dt
        Qxx=Q+A.T@P@A
        qx=q+A.T@p
        Hoo=Ro+Bo.T@P@Bo
        Hss=Rss+Bs.T@P@Bs
        Hos=Bo.T@P@Bs
        ho=(2*cfg.gamma_o*cfg.dt)*Uo[k]+Bo.T@p
        hs=(-2*cfg.gamma_s*cfg.dt)*Us[k]+Bs.T@p
        Gx=np.vstack([Bo.T@P@A, Bs.T@P@A])
        g=np.hstack([ho,hs])
        G=np.block([[Hoo,Hos],[Hos.T,Hss]])
        # Regularize toward min curvature for observers and max curvature for spoofer.
        G[:mo,:mo]+=cfg.regularization*np.eye(mo)
        G[mo:,mo:]-=cfg.regularization*np.eye(ms)
        try:
            K=np.linalg.solve(G,Gx); a=np.linalg.solve(G,g)
        except np.linalg.LinAlgError:
            K=np.linalg.pinv(G)@Gx; a=np.linalg.pinv(G)@g
        Ko[k]=K[:mo]; Ks[k]=K[mo:]; ao[k]=a[:mo]; ass[k]=a[mo:]
        # Value update after saddle controls du=-K dx-a.
        P=Qxx-Gx.T@K
        p=qx-Gx.T@a
        P=0.5*(P+P.T)
    return Ko,Ks,ao,ass


def forward_update(x0,Xnom,Uo,Us,Ko,Ks,ao,ass,cfg,eta):
    X=np.zeros_like(Xnom); X[0]=x0; Uon=np.zeros_like(Uo); Usn=np.zeros_like(Us)
    for k in range(cfg.N):
        dx=X[k]-Xnom[k]
        duo=-(Ko[k]@dx)-eta*ao[k]
        dus=-(Ks[k]@dx)-eta*ass[k]
        Uon[k]=clip_group_norms(Uo[k]+duo,3,cfg.observer_accel_max)
        Usn[k]=clip_group_norms(Us[k]+dus,3,cfg.spoofer_accel_max)
        X[k+1]=step(X[k],Uon[k],Usn[k],cfg.dt)
    return X,Uon,Usn


def solve_game(x0,cfg,Uo0=None,Us0=None,verbose=True):
    Uo=np.zeros((cfg.N,9)) if Uo0 is None else np.asarray(Uo0,float).copy()
    Us=np.zeros((cfg.N,3)) if Us0 is None else np.asarray(Us0,float).copy()
    X=rollout(x0,Uo,Us,cfg); hist=[]
    for it in range(cfg.max_iter):
        J=total_cost(X,Uo,Us,cfg); hist.append(J)
        Ko,Ks,ao,ass=backward_pass(X,Uo,Us,cfg)
        # Games need not have a monotone scalar line search. Use a small fixed step,
        # as in the paper, and accept the locally updated trajectory.
        Xn,Uon,Usn=forward_update(x0,X,Uo,Us,Ko,Ks,ao,ass,cfg,cfg.step_size)
        change=max(np.max(np.abs(Uon-Uo)),np.max(np.abs(Usn-Us)))
        X,Uo,Us=Xn,Uon,Usn
        if verbose: print(f'iter {it:02d} | game value {J: .6f} | max control change {change:.3e}')
        if change<cfg.tol: break
    return {'X':X,'Uo':Uo,'Us':Us,'Ko':Ko,'Ks':Ks,'history':np.asarray(hist),'iterations':len(hist),'value':total_cost(X,Uo,Us,cfg)}

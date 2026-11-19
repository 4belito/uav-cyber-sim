from __future__ import annotations
import numpy as np

C = 299_792_458.0


def split_state(x):
    x=np.asarray(x,float).reshape(4,6)
    return x[:3,:3],x[:3,3:],x[3,:3],x[3,3:]


def join_state(po,vo,ps,vs):
    return np.vstack([np.hstack([po,vo]),np.hstack([ps,vs])]).reshape(-1)


def step(x, uo, us, dt):
    po,vo,ps,vs=split_state(x)
    uo=np.asarray(uo,float).reshape(3,3); us=np.asarray(us,float).reshape(3)
    po2=po+vo*dt+0.5*uo*dt*dt; vo2=vo+uo*dt
    ps2=ps+vs*dt+0.5*us*dt*dt; vs2=vs+us*dt
    return join_state(po2,vo2,ps2,vs2)


def dynamics_jacobians(dt):
    A=np.eye(24); Bo=np.zeros((24,9)); Bs=np.zeros((24,3))
    for j in range(4):
        b=6*j; A[b:b+3,b+3:b+6]=dt*np.eye(3)
    for i in range(3):
        b=6*i; c=3*i
        Bo[b:b+3,c:c+3]=0.5*dt*dt*np.eye(3); Bo[b+3:b+6,c:c+3]=dt*np.eye(3)
    b=18; Bs[b:b+3,:]=0.5*dt*dt*np.eye(3); Bs[b+3:b+6,:]=dt*np.eye(3)
    return A,Bo,Bs


def doppler_jacobian_target(po,vo,ps,vs,fc):
    r=ps-po; rho=np.linalg.norm(r)
    if rho < 1e-6: raise ValueError('Observer and spoofer are too close.')
    e=r/rho; q=vs-vo; lam=C/fc
    P=(np.eye(3)-np.outer(e,e))/rho
    hp=-(q @ P)/lam; hv=-e/lam
    return np.hstack([hp,hv])


def instantaneous_fim(x, fc, sigma_hz, eps=1e-9):
    po,vo,ps,vs=split_state(x); J=eps*np.eye(6)
    for i in range(3):
        H=doppler_jacobian_target(po[i],vo[i],ps,vs,fc).reshape(1,6)
        J += (H.T@H)/(sigma_hz**2)
    return J


def info_score(x, fc, sigma_hz, eps=1e-6):
    J=instantaneous_fim(x,fc,sigma_hz,eps)
    sign,val=np.linalg.slogdet(J)
    return float(val if sign>0 else -1e12)


def running_cost(x,uo,us,cfg):
    # Observer minimizes. Spoofer maximizes.
    info=-info_score(x,cfg.fc_hz,cfg.sigma_hz,cfg.fim_eps)
    return info + cfg.gamma_o*np.dot(uo,uo) - cfg.gamma_s*np.dot(us,us)


def accumulated_fim(xs,cfg):
    J=cfg.fim_eps*np.eye(6); out=[]
    for x in xs:
        J += instantaneous_fim(x,cfg.fc_hz,cfg.sigma_hz,0.0)*cfg.dt
        out.append(J.copy())
    return np.asarray(out)


def clip_group_norms(u, group, limit):
    z=np.asarray(u,float).copy().reshape(-1,group)
    for i in range(len(z)):
        n=np.linalg.norm(z[i])
        if n>limit: z[i]*=limit/n
    return z.reshape(-1)

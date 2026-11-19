from __future__ import annotations
import sys
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent; PROJECT_ROOT=HERE.parents[1] if HERE.name=='differential_game' else HERE
RESULTS=PROJECT_ROOT/'results'/'doppler'/'differential_game'; RUNS=RESULTS/'runs'; FIGS=RESULTS/'figures'
CASES=['passive','observer_only','zero_sum_game']; LABEL={'passive':'Passive baseline','observer_only':'Observer-only planning','zero_sum_game':'Zero-sum game'}

def load(): return {c:np.load(RUNS/c/'trajectory.npz') for c in CASES}
def save(fig,name): FIGS.mkdir(parents=True,exist_ok=True); fig.savefig(FIGS/f'{name}.png',dpi=300,bbox_inches='tight'); fig.savefig(FIGS/f'{name}.pdf',bbox_inches='tight'); plt.close(fig)
def style(): plt.rcParams.update({'figure.figsize':(6.2,4.2),'font.size':11,'axes.titlesize':13,'axes.labelsize':11,'legend.fontsize':8,'lines.linewidth':2})

def trajectories(D):
    fig=plt.figure(figsize=(8,5.5)); ax=fig.add_subplot(111,projection='3d')
    for c in CASES:
        X=D[c]['X'].reshape(-1,4,6)
        for i in range(3): ax.plot(X[:,i,0],X[:,i,1],X[:,i,2],alpha=.7,label=LABEL[c] if i==0 else None)
        ax.plot(X[:,3,0],X[:,3,1],X[:,3,2],linestyle='--',linewidth=2.5,label=f"Spoofer — {LABEL[c]}")
    ax.set(xlabel='x [m]',ylabel='y [m]',zlabel='z [m]',title='Observer–Spoofer Trajectory Game'); ax.view_init(25,-55); ax.legend(frameon=False,fontsize=7); save(fig,'game_3d_trajectories')

def metric(D,key,ylabel,name,log=False):
    fig,ax=plt.subplots()
    for c in CASES: ax.plot(D[c]['time'],np.maximum(D[c][key],1e-14) if log else D[c][key],label=LABEL[c])
    if log: ax.set_yscale('log')
    ax.set(xlabel='Time [s]',ylabel=ylabel,title=name); ax.grid(alpha=.25); ax.legend(frameon=False); fig.tight_layout(); save(fig,name.lower().replace(' ','_').replace('–','_'))

def controls(D):
    d=D['zero_sum_game']; t=d['time'][:-1]; Uo=d['Uo'].reshape(-1,3,3); Us=d['Us']
    fig,ax=plt.subplots()
    for i in range(3): ax.plot(t,np.linalg.norm(Uo[:,i,:],axis=1),label=f'Observer {i+1}')
    ax.plot(t,np.linalg.norm(Us,axis=1),label='Spoofer',linestyle='--'); ax.set(xlabel='Time [s]',ylabel='Acceleration magnitude [m/s²]',title='Game Control Actions'); ax.grid(alpha=.25); ax.legend(frameon=False); fig.tight_layout(); save(fig,'game_control_actions')

def separation(D):
    fig,ax=plt.subplots()
    for c in CASES:
        X=D[c]['X'].reshape(-1,4,6); dist=np.linalg.norm(X[:,:3,:3]-X[:,None if False else 3,:3][:,None,:],axis=2)
        ax.plot(D[c]['time'],dist.mean(axis=1),label=LABEL[c])
    ax.set(xlabel='Time [s]',ylabel='Mean observer–spoofer range [m]',title='Observer–Spoofer Range'); ax.grid(alpha=.25); ax.legend(frameon=False); fig.tight_layout(); save(fig,'observer_spoofer_range')

def convergence(D):
    h=D['zero_sum_game']['history']; fig,ax=plt.subplots(); ax.plot(np.arange(len(h)),h,marker='o'); ax.set(xlabel='Iteration',ylabel='Game value',title='Iterative LQ Game Convergence'); ax.grid(alpha=.25); fig.tight_layout(); save(fig,'game_solver_convergence')

def main():
    style(); D=load(); trajectories(D); metric(D,'logdet',r'$\log\det(J)$','Accumulated Doppler Information'); metric(D,'lambda_min',r'$\lambda_{min}(J)$','Weakest Information Direction',True); metric(D,'instantaneous_info','Instantaneous log-det score','Instantaneous Doppler Geometry'); controls(D); separation(D); convergence(D); print(f'Figures saved to {FIGS}')
if __name__=='__main__': main()

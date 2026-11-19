from __future__ import annotations
import csv, json, sys
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parent
PROJECT_ROOT=HERE.parents[1] if HERE.name=='differential_game' else HERE
sys.path.insert(0,str(HERE))
from game_model import join_state,split_state,accumulated_fim,info_score,step
from ilq_zero_sum import GameConfig,solve_game,rollout

RESULTS=PROJECT_ROOT/'results'/'doppler'/'differential_game'

def initial_state():
    po=np.array([[180.,0.,110.],[-90.,155.9,125.],[-90.,-155.9,140.]])
    vo=np.array([[0.,10.,0.],[-8.66,-5.,0.],[8.66,-5.,0.]])
    ps=np.array([-120.,-60.,80.]); vs=np.array([5.,2.,0.2])
    return join_state(po,vo,ps,vs)

def passive_spoofer_baseline(x0,cfg):
    Uo=np.zeros((cfg.N,9)); Us=np.zeros((cfg.N,3)); X=rollout(x0,Uo,Us,cfg)
    return X,Uo,Us

def information_aware_observers_nonadversarial(x0,cfg):
    # Make spoofer maneuver prohibitively expensive, approximating a fixed-control target.
    c=GameConfig(**{**cfg.__dict__,'gamma_s':1e6,'max_iter':cfg.max_iter})
    r=solve_game(x0,c,verbose=False)
    return r['X'],r['Uo'],np.zeros_like(r['Us'])

def save_case(name,X,Uo,Us,cfg,history=None):
    d=RESULTS/'runs'/name; d.mkdir(parents=True,exist_ok=True)
    t=np.arange(cfg.N+1)*cfg.dt; fim=accumulated_fim(X,cfg)
    logdet=np.array([np.linalg.slogdet(J)[1] for J in fim]); lmin=np.array([np.linalg.eigvalsh(J)[0] for J in fim])
    inst=np.array([info_score(x,cfg.fc_hz,cfg.sigma_hz,cfg.fim_eps) for x in X])
    np.savez_compressed(d/'trajectory.npz',time=t,X=X,Uo=Uo,Us=Us,fim=fim,logdet=logdet,lambda_min=lmin,instantaneous_info=inst,history=np.array([] if history is None else history))
    with (d/'summary.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['case','final_logdet','final_lambda_min','observer_effort','spoofer_effort'])
        w.writerow([name,logdet[-1],lmin[-1],cfg.dt*np.sum(Uo**2),cfg.dt*np.sum(Us**2)])
    return dict(case=name,final_logdet=float(logdet[-1]),final_lambda_min=float(lmin[-1]),observer_effort=float(cfg.dt*np.sum(Uo**2)),spoofer_effort=float(cfg.dt*np.sum(Us**2)))

def main():
    cfg=GameConfig(); x0=initial_state(); RESULTS.mkdir(parents=True,exist_ok=True)
    print('='*84); print('DOPPLER ZERO-SUM ITERATIVE LQ GAME'); print('='*84)
    print(f'Horizon {cfg.horizon_s:.1f}s | dt {cfg.dt:.2f}s | nodes {cfg.N}')
    summaries=[]
    X,Uo,Us=passive_spoofer_baseline(x0,cfg); summaries.append(save_case('passive',X,Uo,Us,cfg))
    X,Uo,Us=information_aware_observers_nonadversarial(x0,cfg); summaries.append(save_case('observer_only',X,Uo,Us,cfg))
    result=solve_game(x0,cfg,verbose=True); summaries.append(save_case('zero_sum_game',result['X'],result['Uo'],result['Us'],cfg,result['history']))
    (RESULTS/'data').mkdir(parents=True,exist_ok=True)
    with (RESULTS/'data'/'comparison.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=summaries[0].keys()); w.writeheader(); w.writerows(summaries)
    with (RESULTS/'data'/'config.json').open('w') as f: json.dump(cfg.__dict__,f,indent=2)
    print('\nCASE COMPARISON')
    for s in summaries: print(f"{s['case']:<18} logdet={s['final_logdet']:9.3f} | lmin={s['final_lambda_min']:.3e} | Eo={s['observer_effort']:.2f} | Es={s['spoofer_effort']:.2f}")
    print(f'\nSaved under: {RESULTS}')

if __name__=='__main__': main()

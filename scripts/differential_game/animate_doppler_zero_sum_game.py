from __future__ import annotations
from pathlib import Path
import shutil
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation,FFMpegWriter
import numpy as np

HERE=Path(__file__).resolve().parent; PROJECT_ROOT=HERE.parents[1] if HERE.name=='differential_game' else HERE
RESULTS=PROJECT_ROOT/'results'/'doppler'/'differential_game'; RUNS=RESULTS/'runs'; OUT=RESULTS/'animations'

def main():
    if shutil.which('ffmpeg') is None: raise RuntimeError('ffmpeg not found on PATH')
    base=np.load(RUNS/'observer_only'/'trajectory.npz'); game=np.load(RUNS/'zero_sum_game'/'trajectory.npz')
    tb=base['time']; Xb=base['X'].reshape(-1,4,6); Xg=game['X'].reshape(-1,4,6)
    fig=plt.figure(figsize=(12.8,7.2)); ax1=fig.add_axes([.04,.38,.43,.54],projection='3d'); ax2=fig.add_axes([.53,.38,.43,.54],projection='3d'); ax3=fig.add_axes([.08,.08,.39,.20]); ax4=fig.add_axes([.56,.08,.39,.20])
    allp=np.concatenate([Xb[:,:,:3].reshape(-1,3),Xg[:,:,:3].reshape(-1,3)]); mins=allp.min(0)-30; maxs=allp.max(0)+30
    for ax,title in [(ax1,'Observer Planning — Passive Spoofer'),(ax2,'Zero-Sum Game — Evasive Spoofer')]:
        ax.set(xlim=(mins[0],maxs[0]),ylim=(mins[1],maxs[1]),zlim=(mins[2],maxs[2]),xlabel='x [m]',ylabel='y [m]',zlabel='z [m]',title=title); ax.view_init(25,-55)
    artists=[]
    for ax in (ax1,ax2):
        lines=[]; pts=[]
        for i in range(3):
            l,=ax.plot([],[],[],lw=2,label=f'Observer {i+1}'); p,=ax.plot([],[],[],marker='o',ls='None',ms=7); lines.append(l); pts.append(p)
        sl,=ax.plot([],[],[],lw=2.5,ls='--',label='Spoofer'); sp,=ax.plot([],[],[],marker='*',ls='None',ms=13); ax.legend(frameon=False,fontsize=8)
        artists.append((lines,pts,sl,sp))
    ax3.set(xlim=(tb[0],tb[-1]),ylim=(min(base['logdet'].min(),game['logdet'].min())-2,max(base['logdet'].max(),game['logdet'].max())+2),xlabel='Time [s]',ylabel=r'$\log\det(J)$',title='Accumulated Information'); ax3.grid(alpha=.25)
    binfo,=ax3.plot([],[],label='Passive spoofer'); ginfo,=ax3.plot([],[],label='Evasive spoofer'); ax3.legend(frameon=False,fontsize=8)
    ax4.set(xlim=(tb[0],tb[-1]),xlabel='Time [s]',ylabel='Acceleration [m/s²]',title='Adversarial Control'); ax4.grid(alpha=.25)
    Uog=game['Uo'].reshape(-1,3,3); Usg=game['Us']; ymax=max(np.linalg.norm(Uog,axis=2).max(),np.linalg.norm(Usg,axis=1).max())*1.15; ax4.set_ylim(0,max(ymax,.1)); ol,=ax4.plot([],[],label='Mean observer'); sl,=ax4.plot([],[],ls='--',label='Spoofer'); ax4.legend(frameon=False,fontsize=8)
    txt=fig.text(.5,.96,'',ha='center',fontsize=14)
    def set_scene(pack,X,k):
        lines,pts,sline,spt=pack
        for i in range(3):
            tr=X[:k+1,i,:3]; lines[i].set_data(tr[:,0],tr[:,1]); lines[i].set_3d_properties(tr[:,2]); cur=X[k,i,:3]; pts[i].set_data([cur[0]],[cur[1]]); pts[i].set_3d_properties([cur[2]])
        tr=X[:k+1,3,:3]; sline.set_data(tr[:,0],tr[:,1]); sline.set_3d_properties(tr[:,2]); cur=X[k,3,:3]; spt.set_data([cur[0]],[cur[1]]); spt.set_3d_properties([cur[2]])
    def update(k):
        set_scene(artists[0],Xb,k); set_scene(artists[1],Xg,k); binfo.set_data(tb[:k+1],base['logdet'][:k+1]); ginfo.set_data(tb[:k+1],game['logdet'][:k+1]); kk=min(k,len(Usg)); ol.set_data(tb[:kk],np.linalg.norm(Uog[:kk],axis=2).mean(1)); sl.set_data(tb[:kk],np.linalg.norm(Usg[:kk],axis=1)); txt.set_text(f'Time: {tb[k]:.2f} s'); return []
    ani=FuncAnimation(fig,update,frames=len(tb),interval=80,blit=False); OUT.mkdir(parents=True,exist_ok=True); path=OUT/'observer_vs_evasive_spoofer.mp4'; ani.save(path,writer=FFMpegWriter(fps=12,codec='libx264',bitrate=6000,extra_args=['-pix_fmt','yuv420p']),dpi=150); plt.close(fig); print(f'Saved {path}')
if __name__=='__main__': main()

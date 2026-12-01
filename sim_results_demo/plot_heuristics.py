# Report figures: map + planned (A*) and driven (/odom) paths for both heuristics.
import json,os,numpy as np,matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt, yaml
from PIL import Image
D=os.path.dirname(os.path.abspath(__file__)); os.chdir(D)
im=np.array(Image.open('room.pgm')); ox,oy=yaml.safe_load(open('room.yaml'))['origin'][:2]; h,w=im.shape
ext=[ox,ox+w*.05,oy+.05,oy+.05+h*.05]
R={H:json.load(open(f'{H}/out.json')) for H in('euclidean','manhattan')}
COL={'euclidean':'#2a78d6','manhattan':'#e34948'}
def base(ax,t):
    ax.imshow(im,cmap='gray',extent=ext,vmin=-40,vmax=254); ax.set_xlim(2,7.9); ax.set_ylim(-.5,5.6); ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title(t); ax.grid(alpha=.35,lw=.5)
def marks(ax,r):
    pts=[('Start',(3.2,0.525),'o','#0b0b0b'),('Goal 1',r[0]['goal'],'*','#1baf7a'),('Goal 2 (starts from goal 1)',r[1]['goal'],'P','#4a3aa7')]
    for n,p,m,c in pts: ax.plot(*p,m,color=c,ms=13 if m=='*' else 9,mec='white',mew=1.2,label=n,zorder=6,ls='none')
for H in R:
    f,ax=plt.subplots(figsize=(6.4,6.2)); base(ax,f'{H.capitalize()} heuristic (simulation)')
    for k,r in enumerate(R[H]):
        p=np.array(r['plan']); o=np.array(r['odom'])[:,1:]
        ax.plot(*p.T,'-' if k==0 else '--',color=COL[H],lw=2,label=f'A* plan to goal {k+1}')
        ax.plot(*o.T,':',color='#0b0b0b',lw=1.3,label='Driven path (/odom)' if k==0 else None)
    marks(ax,R[H]); ax.legend(loc='lower center',bbox_to_anchor=(.5,-.32),ncol=2,fontsize=8); f.savefig(f'{H}_sim.png',dpi=200,bbox_inches='tight')
f,ax=plt.subplots(figsize=(6.4,6.2)); base(ax,'Euclidean vs Manhattan A* plans (simulation)')
for H,s,l in(('euclidean','-',4),('manhattan','--',1.6)):
    for k,r in enumerate(R[H]): ax.plot(*np.array(r['plan']).T,s,color=COL[H],lw=l,label=H.capitalize()+' plan' if k==0 else None)
marks(ax,R['euclidean']); ax.legend(loc='lower center',bbox_to_anchor=(.5,-.28),ncol=2,fontsize=8); f.savefig('comparison_sim.png',dpi=200,bbox_inches='tight')

import json, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
import os
HERE=os.path.dirname(os.path.abspath(__file__)); OUT=os.path.join(HERE,'..','docs','figures')
d=json.load(open(os.path.join(HERE,'results.json')))
plt.rcParams.update({'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
# GDOP maps
fig,ax=plt.subplots(1,2,figsize=(12,4.8),constrained_layout=True)
for a,(g,anc,t) in zip(ax,[(d['g'],[(0,0),(22,0),(0,16),(22,16)],'Anchors in the corners'),(d['g2'],[(b['x'],b['y']) for b in d['B']],'Anchors nearly in a line')]):
    im=a.imshow(np.array(g,dtype=float),origin='lower',extent=[0,22,0,16],vmin=0.5,vmax=4,cmap='viridis_r')
    a.scatter(*zip(*anc),marker='^',s=90,c='#ff5a36',edgecolor='white',zorder=3,label='UWB anchor',clip_on=False)
    a.set_title(t,pad=10);a.set_xlim(-1,23);a.set_ylim(-1,17);a.set_xlabel('x (m)');a.set_ylabel('y (m)')
fig.colorbar(im,ax=ax,label='GDOP (lower is better)',shrink=.9)
ax[0].legend(loc='upper center',bbox_to_anchor=(0.5,-0.18),frameon=False)
fig.savefig(os.path.join(OUT,'gdop.webp'),dpi=130)
# error vs noise
fig,a=plt.subplots(figsize=(6.4,4.2),constrained_layout=True)
ks=sorted(d['stat'],key=float);x=[float(k)*100 for k in ks]
a.plot(x,[d['stat'][k]['p50']*100 for k in ks],'o-',c='#2f6fdf',label='median')
a.plot(x,[d['stat'][k]['p95']*100 for k in ks],'o-',c='#f08a24',label='95th percentile')
a.set_xlabel('Range noise per anchor, 1σ (cm)');a.set_ylabel('Position error (cm)');a.set_title('Solver error vs. ranging noise (4 anchors, 22×16 m)',fontsize=11);a.legend(frameon=False);a.grid(alpha=.25)
fig.savefig(os.path.join(OUT,'error_vs_noise.webp'),dpi=130)
# tracks
fig,ax=plt.subplots(1,3,figsize=(13,3.9),constrained_layout=True,sharey=True)
path=np.array(d['path'])
for a,f,t in zip(ax,['none','oneeuro','kalman'],['Raw solve','One-Euro filter','Constant-velocity Kalman']):
    tr=np.array([p for p in d['filt'][f]['track'] if p]);a.plot(path[:,0],path[:,1],c='#bbb',lw=4,label='true path');a.plot(tr[:,0],tr[:,1],c='#2f6fdf',lw=1)
    a.set_title(f"{t}\nmedian {d['filt'][f]['p50']*100:.0f} cm",fontsize=11);a.set_aspect('equal');a.set_xlabel('x (m)')
ax[0].set_ylabel('y (m)');ax[0].legend(frameon=False,loc='lower left',fontsize=9)
fig.savefig(os.path.join(OUT,'tracks.webp'),dpi=130)

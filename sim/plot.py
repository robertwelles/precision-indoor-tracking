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
# blocked paths (sim/blocked.js)
INK,MUTED='#191919','#666666'
COL={'Least squares + Kalman':'#f47230','Range tracker':'#00b894','Map tracker':'#257de0'}
b=json.load(open(os.path.join(HERE,'blocked.json')));w=b['world'];scene=b['results'][2]
fig,ax=plt.subplots(1,3,figsize=(13,4.7),constrained_layout=True,sharey=True)
for a,(name,c) in zip(ax,COL.items()):
    m=scene['methods'][name]
    for s in w['shelves']: a.add_patch(plt.Rectangle((s['x0'],s['y0']),s['x1']-s['x0'],s['y1']-s['y0'],color='#d9d9d6',lw=0))
    a.plot(*zip(*b['truth']),color='#a8a8a4',lw=4,label='true path')
    a.plot(*zip(*[p for p in m['track'] if p]),color=c,lw=1.5,label='tracked')
    a.scatter([p['x'] for p in w['anchors']],[p['y'] for p in w['anchors']],marker='^',s=60,c=INK,zorder=3,clip_on=False,label='anchor')
    a.set_title(f"{name}\nmedian {m['p50']*100:.0f} cm, 95% under {m['p95']*100:.0f} cm",fontsize=11,color=INK)
    a.set_aspect('equal');a.set_xlim(-.5,22.5);a.set_ylim(-.5,16.5);a.set_xlabel('x (m)',color=MUTED);a.tick_params(colors=MUTED)
ax[0].set_ylabel('y (m)',color=MUTED)
h,l=ax[0].get_legend_handles_labels();fig.legend(h,l,loc='outside lower center',ncols=3,frameon=False,fontsize=10)
fig.savefig(os.path.join(OUT,'blocked_tracks.webp'),dpi=130)
fig,ax=plt.subplots(1,2,figsize=(11,3.9),constrained_layout=True,sharey=True)
for a,r in zip(ax,b['results'][1:]):
    for name,c in COL.items(): a.plot(np.array(r['methods'][name]['cdf'])*100,np.arange(101),color=c,lw=2,label=name)
    a.set_xlim(0,150);a.set_ylim(0,100);a.grid(alpha=.2);a.tick_params(colors=MUTED)
    a.set_title(f"{r['name'].split(', ')[1]}, {r['blocked']*100:.0f}% of paths blocked by shelves",fontsize=11,color=INK);a.set_xlabel('Position error (cm)',color=MUTED)
ax[0].set_ylabel('Share of fixes within error (%)',color=MUTED);ax[1].legend(frameon=False,loc='lower right')
fig.savefig(os.path.join(OUT,'blocked_error.webp'),dpi=130)

"""Regenerate the static review figure from the two Pose2 logs."""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator

def read(file):
    return np.genfromtxt(file,delimiter=',',names=True)
old,new=map(read,['old-laps.csv','src-laps.csv'])
i=(old['weak']==1e-9)&(old['offset']==1)
assert i.sum()==40 and (old['seed'][i]==new['seed'][i]).all()
ink='#152E40'
grey='#455D6B'
amber='#A64217'
teal='#007267'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'text.color':ink,'axes.labelcolor':grey,'xtick.color':grey,'ytick.color':grey,'svg.fonttype':'none'})
fig=plt.figure(figsize=(11.8,5.8),facecolor='white')
def label(x,y,s,size=11,**kw):
    fig.text(x,y,s,fontsize=size,**kw)
label(.045,.922,'GNC   /   CORRELATED LOOP CLOSURE',10,weight='bold',color=teal)
label(.045,.837,'Preserving a weak direction in a pose graph',22,weight='bold')
label(.045,.774,'Simulated 80 m inspection lap   ·   85 poses   ·   40 paired noise draws   ·   near-degenerate loop',12,color=grey)
ax=fig.add_axes([.082,.227,.255,.425])
bx=fig.add_axes([.45,.227,.515,.425])
for a in (ax,bx):
    a.grid(True,color='#DFE7EA',linewidth=.75)
    a.set_axisbelow(True)
    a.spines[:].set_visible(False)
    a.tick_params(length=0,pad=6,labelsize=10)
ax.set_title('A    Inspection route',loc='left',pad=14,fontweight='bold',fontsize=13)
ax.plot([0,20,20,0,0],[0,0,20,20,0],color=ink,linewidth=2)
ax.scatter(0,0,color=teal,s=62,zorder=4)
ax.annotate('Start / end',(0,0),(2,2),fontsize=10,color=teal)
ax.annotate('',(12,0),(7,0),arrowprops=dict(color=ink,arrowstyle='-|>',mutation_scale=18))
ax.set(xlim=(-2,22),ylim=(-2,22),xticks=[0,10,20],yticks=[0,10,20],xlabel='x (m)',ylabel='y (m)')
ax.set_aspect('equal')
bx.set_title('B    Endpoint distance from unweighted LM (m)',loc='left',pad=14,fontweight='bold',fontsize=13)
u=old['delta_m'][i];v=new['delta_m'][i]
idx=np.argsort(u)
t=np.arange(1,41)
bx.vlines(t,u[idx],v[idx],color='#B6C5CC',linewidth=1.1)
for arr,marker,color in [(u,'o',amber),(v,'s',teal)]:
    bx.scatter(t,arr[idx],s=24,c=color,marker=marker,zorder=4,linewidths=0)
bx.set(xlim=(0,41),ylim=(-.015,max(max(u),max(v))*1.12),xticks=[1,10,20,30,40],xlabel='Paired runs ordered by baseline gap')
bx.yaxis.set_major_locator(MaxNLocator(5))
fig.add_artist(Line2D([.045,.965],[.117,.117],color='#D0DBE0',lw=1,transform=fig.transFigure))
label(.045,.053,'MAXIMUM GAP',10,weight='bold')
label(.205,.05,'●  Baseline   %.3f m'%np.max(u),12,weight='bold',color=amber)
label(.465,.05,'■  Direct scaling   %.1e m'%np.max(v),12,weight='bold',color=teal)
label(.795,.052,'Synthetic stress test',10,color=grey)
fig.savefig('gnc-loop.png',dpi=200)
fig.savefig('gnc-loop.svg')
fig.savefig('gnc-small.png',dpi=75)

import json, sys, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
r = json.load(open(sys.argv[1])); out = sys.argv[2]
S = r['samples']; P = r['phases']; L = r['launches']
t=[s[0] for s in S]; x=[s[1] for s in S]; y=[s[2] for s in S]
fly=[s[4] for s in S]; tgt=[s[5] for s in S]; tur=[s[6] for s in S]; flap=[s[7] for s in S]; run=[s[9] for s in S]
fig = plt.figure(figsize=(13, 6.2), dpi=130)
ax = fig.add_axes([0.04, 0.08, 0.40, 0.84])
ax.add_patch(Rectangle((-72,-72),144,144,fill=False,lw=2,color='#333'))
ax.add_patch(Rectangle((-19.5,-24.7),39,49.4,color='#ddd',label='HIVE base (approx.)'))
for cx,cy,col,up in [(-10,9.4,'#d33',False),(-10,-9.4,'#d33',True),(10,-9.4,'#36c',True),(10,9.4,'#36c',False)]:
    ax.add_patch(Rectangle((cx-6,cy-6),12,12,fill=up,alpha=0.35 if up else 1,ec=col,fc=col,lw=1.5,ls='-' if up else '--'))
ax.axvline(0,color='#999',lw=0.8,ls=':')
phase_at = lambda tt: [p[1] for p in P if p[0] <= tt][-1] if any(p[0] <= tt for p in P) else 'init'
cols = {'turn back':'#e90','turret home':'#09c','last look':'#e90','strafe to':'#555','forward':'#555','drive':'#555','scan':'#e90','aim':'#e90','shoot':'#2a2','strafe back':'#76c','go to':'#76c','intake':'#76c','back':'#76c','park':'#09c'}
def col(ph):
    for k,v in cols.items():
        if ph.startswith(k): return v
    return '#555'
for i in range(1,len(S)):
    if not run[i]: continue
    ax.plot(x[i-1:i+1], y[i-1:i+1], color=col(phase_at(t[i])), lw=2.2)
ax.plot(x[0],y[0],'ks',ms=8); ax.annotate('start',(x[0],y[0]),xytext=(4,6),textcoords='offset points')
ax.plot(x[-1],y[-1],'k^',ms=8); ax.annotate('end',(x[-1],y[-1]),xytext=(4,-12),textcoords='offset points')
for l in L:
    i=min(range(len(t)),key=lambda k:abs(t[k]-l['t'])); ax.plot(x[i],y[i],'*',color='#2a2' if l['good'] else '#d33',ms=13)
ngood=sum(1 for l in L if l['good'])
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([],[],color='#555',lw=2,label='drive forward, then strafe'),Line2D([],[],color='#e90',lw=2,label='aim'),
    Line2D([],[],color='#76c',lw=2,label='strafe back'),Line2D([],[],color='#09c',lw=2,label='park forward'),
    Line2D([],[],marker='*',color='#2a2',ls='',ms=11,label='shots: %d of %d on target' % (ngood, len(L))),
    Rectangle((0,0),1,1,fc='#d33',alpha=0.35,label='red CELL facing up')],loc='lower left',fontsize=8,framealpha=0.9)
ax.set_xlim(-74,74); ax.set_ylim(-74,74); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
ax.set_title(sys.argv[3] if len(sys.argv) > 3 else 'Simulated RED auto, top view (placeholder drive times)',fontsize=11)
ax.text(0,-70,'audience side',ha='center',fontsize=8,color='#666')
a1 = fig.add_axes([0.52, 0.56, 0.45, 0.36]); a2 = fig.add_axes([0.52, 0.10, 0.45, 0.36], sharex=a1)
rpm=[v*60/28 for v in fly]; trpm=[v*60/28 for v in tgt]
a1.plot(t,rpm,color='#c50',lw=1.6,label='flywheel'); a1.plot(t,trpm,color='#333',ls='--',lw=1,label='target 2300')
for l in L: a1.axvline(l['t'],color='#2a2',lw=0.8,alpha=0.6)
a1.set_ylabel('flywheel RPM'); a1.legend(fontsize=8,loc='lower right'); a1.set_title('Flywheel, flap and turret during AUTO',fontsize=11)
a1.set_ylim(0,2800); plt.setp(a1.get_xticklabels(),visible=False)
a2.plot(t,tur,color='#36c',lw=1.6,label='turret angle (deg, + = right)')
a2b=a2.twinx(); a2b.fill_between(t,[f for f in flap],step='mid',color='#2a2',alpha=0.25,label='flap position (TeleOp: 0 = open)'); a2b.set_ylim(0,1.2); a2b.set_yticks([0,0.3]); a2b.set_ylabel('flap')
for l in L: a2.axvline(l['t'],color='#2a2',lw=0.8,alpha=0.6)
a2.set_xlabel('match time (s)'); a2.set_ylabel('turret (deg)')
a2.set_xlim(0, max(10, (r.get('doneAt') or 28) + 2))
h1,l1=a2.get_legend_handles_labels(); h2,l2=a2b.get_legend_handles_labels(); a2.legend(h1+h2,l1+l2,fontsize=8,loc='upper right')
fig.savefig(out); print('saved', out)

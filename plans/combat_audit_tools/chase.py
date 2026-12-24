# args: tools-dir seed fights grace dead pop. grace/dead = whole-voxel air_gap as the game reads it; mode 'x' as 7th arg = exact lift above standing height. Charge a beetle that drives back at you, keep chasing: who leaves the ground, how far is it pushed.
import sys,warnings; warnings.filterwarnings('ignore'); D_=sys.argv[1]; t=open(D_+'/sim.py').read()
a="if dr and not b.airborne_h:\n"; assert t.count(a)==1
t=t.replace(a,"if dr:\n                g_=lift(b) if EX else b.air_gap; dm=1. if g_<=GR else max(0.,1-(g_-GR)/(DE-GR)); DM.append((b.color,lift(b)>.3,dm))\n").replace("f=120*(1+b.forward_bonus)","f=dm*120*(1+b.forward_bonus)")
t=t.replace("rows.append(dict(","rows.append(dict(ga=lift(a),gv=lift(v),"); EX=len(sys.argv)>7; DM=[]; lift=lambda b:max(0.,b.air_gap+b.y%1-.5); exec(t); GR,DE=float(sys.argv[4]),float(sys.argv[5])
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
P['HIT_POP']=float(sys.argv[6]); rng=np.random.default_rng(int(sys.argv[2])); K=[]
for ta in TID:
    for tv in('rhino','stag'):
        for i in range(int(sys.argv[3])):
            ns['physics_frame']+=1000; rows,a,v=fight(rng,ta,tv,'both',110); c=[r['c'] for r in rows]
            if not any(c): continue
            f=c.index(True); R=rows[f:]; A=np.array([r['a'] for r in R]); V=np.array([r['v'] for r in R]); d=V[0,[0,2]]-A[0,[0,2]]; d/=np.linalg.norm(d); pr=(V[:,[0,2]]-V[0,[0,2]])@d
            K.append([pr[min(40,len(pr)-1)],pr[-1],pr.max(),np.mean([r['ga']>.3 for r in R]),np.mean([r['gv']>.3 for r in R]),A[:,1].max(),V[:,1].max(),sum(c)])
u=[d for c,l,d in DM if l and c==6]; K=[k+[np.mean(u) if u else 1.] for k in K]
print(','.join('%.4f'%x for x in np.mean(K,0)),len(K))

# args: tools-dir seed fights [0,share...] (share = sim-only pop given at once as upward speed = share x sideways speed gained). Every REAL hit on a beetle (knock window opened/refreshed): did it pop, how much sideways speed in one step, what blocked the pop.
import sys,warnings; warnings.filterwarnings('ignore'); D_=sys.argv[1]; exec(open(D_+'/sim.py').read())
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
Ls=src.split('\n'); popL=[i+1 for i,l in enumerate(Ls) if 'pending_lift += min(_imp_h' in l]; obc2=bc; ST_=[]
def bc(a,b,p,**k):
    pre=[(q.vx,q.vy,q.vz,getattr(q,'knockback_timer',0.),q.x,q.z,q.y) for q in(a,b)]; n0=len(LOG); obc2(a,b,p,**k)
    for i,q in enumerate((a,b)):
        if getattr(q,'knockback_timer',0.)==P['KNOCKBACK_GRACE'] and k['precomputed_collision']:
            if rep<2 and SH[0]>0 and (pre[i][3]<=0 or rep) and q.vy<1.: q.vy=min(20.,SH[0]*math.hypot(q.vx-pre[i][0],q.vz-pre[i][2]))
            g_=math.hypot(q.vx-pre[i][0],q.vz-pre[i][2]); u_=0.
            if SF[0] is not None:
                n_=SF[0][4:7]; l_=math.sqrt(sum(t*t for t in n_)); u_=(n_[1]/l_ if i==0 else -n_[1]/l_) if l_>.05 else 0.
            if rep>=2 and not q.airborne_h: q.vy=max(q.vy,min(20.,SH[0]*g_*(max(0.,1+u_) if rep==2 else 1.)))   # rep 2 = direction mix, 3 = strength only; no timer, never adds
            dv=math.hypot(q.vx-pre[i][0],q.vz-pre[i][2]); pop=sum(d for c,f,l,d in LOG[n0:] if f=='pending_lift' and l in popL and c==q.color)
            lift=sum(d for c,f,l,d in LOG[n0:] if f=='pending_lift' and l not in popL and c==q.color); ST_.append([ns['physics_frame'],q.color,dv,pre[i][3],pop,lift,q.pending_lift,q.on_ground,math.hypot(q.x-pre[i][4],q.z-pre[i][5]),q.y])
SH=[0.]; LAST={}
for gr,sh,rep in eval(sys.argv[4]):
    P['KNOCKBACK_GRACE']=gr; SH[0]=sh; rng=np.random.default_rng(int(sys.argv[2])); H=[]; DIST=[]; UPS=[]; TOP=[]
    for m in('ram','lift','both'):
        for ta in TID:
            for tv in('rhino','stag'):
                for i in range(int(sys.argv[3])):
                    ns['physics_frame']+=1000; ST_.clear(); rows,a,v=fight(rng,ta,tv,m,80); TOP.append(max(max(r['a'][1],r['v'][1]) for r in rows)); f0=ns['physics_frame']-80
                    for s in ST_:
                        idx=s[0]-f0-1; key='v' if s[1]==6 else 'a'; UPS.append(s[2]); ys=[r[key][1] for r in rows[idx:idx+30]]; H.append(s+[max(ys)-ys[0],m]); mv=rows[min(idx+30,len(rows)-1)][key]; DIST.append(math.hypot(mv[0]-rows[idx][key][0],mv[2]-rows[idx][key][2]))
    big=[h for h in H if h[2]>8]; fresh=[h for h in H if h[3]<=0]; again=[h for h in H if h[3]>0]
    f=lambda L,i:np.mean([h[i] for h in L]) if L else 0
    print(f"grace {gr} direct pop {sh} on repeats {rep}: moved after hit {np.mean(DIST):.1f} | highest per fight mean {np.mean(TOP):.1f} max {max(TOP):.1f} | real hits {len(H)}, fresh {len(fresh)} | big hits (>8 u/s in one step) {len(big)}, with NO pop {sum(h[4]<=0 for h in big)} | sideways speed per hit p50/p90/max",np.percentile([h[2] for h in H],[50,90,100]).round(1))
    for nm,L in(('fresh',fresh),('repeat',again),('big fresh',[h for h in big if h[3]<=0]),('big repeat',[h for h in big if h[3]>0])): print(f"   {nm:10s} n={len(L):3d} sideways {f(L,2):5.1f} pop {f(L,4):4.1f} other lift {f(L,5):4.1f} then rises {f(L,10):4.2f} voxels (over 1: {sum(h[10]>1 for h in L)})")

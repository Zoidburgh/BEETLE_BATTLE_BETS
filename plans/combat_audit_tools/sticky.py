# args: tools-dir seed. Head-to-head fights (both drive): how long horns stay locked, how hard they part. One of the day's changes put back to old at a time.
import sys,warnings,time as TT; warnings.filterwarnings('ignore'); D_=sys.argv[1]; exec(open(D_+'/sim.py').read())
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
P['HIT_GLIDE']=0.; now={k:P.get(k) for k in('HIT_DIRECTION','HIT_SPIN','HIT_POWER','KNOCK_SLIDE','HORN_PUSH_OVERLAP','CROSSING_CONFIRM','PUSH_ONLY_ON_TOUCH','HORN_FOLLOWS_TILT','TILT_DIRECTION')}
old=dict(HIT_DIRECTION=0.,HIT_SPIN=20.,HIT_POWER=1.,KNOCK_SLIDE=.88,HORN_PUSH_OVERLAP=0.,CROSSING_CONFIRM=0.,PUSH_ONLY_ON_TOUCH=0.,HORN_FOLLOWS_TILT=0.,TILT_DIRECTION=0.)
print('now',now)
S={'NOW':{},'ALL OLD':old}; S.update({'old '+k:{k:v} for k,v in old.items()}); S['old power+slide']=dict(HIT_POWER=1.,KNOCK_SLIDE=.88)
for k,vs in dict(HORN_PUSH_OVERLAP=(.5,.75),RESTITUTION=(.2,.4),HIT_POWER=(2.1,2.5),PUSH_SMOOTH_SPEED=(0.,)).items():
    for v in vs: S[f'{k} {v}']={k:v}
now.update({k:P[k] for k in('RESTITUTION','PUSH_SMOOTH_SPEED')})
if len(sys.argv)>3: S={k:v for k,v in S.items() if k in sys.argv[3].split(',')}
N=int(sys.argv[4]) if len(sys.argv)>4 else 5
for nm,ch in S.items():
    P.update(now); P.update(ch); rng=np.random.default_rng(int(sys.argv[2])); L=[];tch=[];hits=[];dist=[];slow=[];kb=[];J=0;H=[];nc=0
    for ta in TID:
        for tv in('rhino','stag'):
            for i in range(N):
                ns['physics_frame']+=200; rows,a,v=fight(rng,ta,tv,'both',150); c=[r['c'] for r in rows]
                if not any(c): nc+=1; continue
                f=c.index(True); c=c[f:]; R=rows[f:]; run=best=0;gap=9; h=0
                for q in c:
                    if q: h+=gap>6; run+=1+(gap if 0<gap<=6 and run else 0); gap=0; best=max(best,run)
                    else:
                        gap+=1
                        if gap>6: run=0
                J+=int((np.abs(np.diff([r['w'] for r in rows]))>2).sum()); H.append(max(max(r['a'][1],r['v'][1]) for r in rows)); L.append(best/60); tch.append(np.mean(c)); hits.append(h/(len(c)/60))
                va=np.array([r['a'] for r in R])[:,[0,2]]; vv=np.array([r['v'] for r in R])[:,[0,2]]
                sp=(np.linalg.norm(np.diff(va,axis=0),axis=1)+np.linalg.norm(np.diff(vv,axis=0),axis=1))*30
                cc=np.array(c[1:]); slow.append((sp[cc]<2).mean() if cc.any() else 0); dist.append(np.linalg.norm(va-vv,axis=1).max()); kb.append(np.linalg.norm(vv-vv[0],axis=1).max())
    print(f"{nm:22s} n={len(L)} longest lock s mean {np.mean(L):.2f} p90 {np.percentile(L,90):.2f} | touching {100*np.mean(tch):.0f}% | separate hits/s {np.mean(hits):.2f} | touching & nearly still {100*np.mean(slow):.0f}% | furthest apart {np.mean(dist):.1f} | victim moved {np.mean(kb):.1f} | spin snaps {J} | height mean {np.mean(H):.1f} max {max(H):.0f}",flush=True)

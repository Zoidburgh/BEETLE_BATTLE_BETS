# PILES: 2, 3 and 4 bots fighting on an endless floor, all types mixed. Do more beetles make crazy throws, bodies left inside each other, jitter, endless stacks? Cost per step.
# Run from repo root: ... pile_check.py [fights per size] [seconds]
import sys,collections as C; A_=sys.argv[1:]; NF=int(A_[0]) if A_ else 6; SEC=float(A_[1]) if len(A_)>1 else 6.
src=open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0]; sys.argv=['x','1','1']; exec(src)
SEC=float(A_[1]) if len(A_)>1 else 6.   # (the tools above have a SEC of their own)
P['HIT_SYSTEM']=1; ns.setdefault('drop_anchor',[None]*4); ns.setdefault('network_manager',None)
def fight_n(types,seed,sec=SEC,squeeze=False):   # squeeze: all others only push at the first one, which stands still
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    rng=random.Random(seed); n=len(types); B=[mk(t,16*math.cos(2*PI*i/n),16*math.sin(2*PI*i/n),PI+2*PI*i/n,5+i) for i,t in enumerate(types)]
    if squeeze: B[0].x=B[0].z=0.; [setattr(b,q,w) for i,b in enumerate(B[1:]) for q,w in(('x',38*math.cos(2*PI*i/(n-1))),('z',38*math.sin(2*PI*i/(n-1))))]
    if squeeze:      # pressed against it from all sides already
        for b in B[1:]:
            l=math.hypot(b.x,b.z); V0=PV(B[0]); b.rotation=math.atan2(-b.z,-b.x)
            for _ in range(200):
                if ((PV(b)[:,None]-V0[None])**2).sum(2).min()<1.7: break
                b.x-=.2*b.x/l; b.z-=.2*b.z/l
    ns['beetles']=B; ns['active_player_count']=n; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; M=[dict(next=0,aim=0.,back=False,up=0,yaw=0,hold=0.) for _ in B]; tc=[False]*n
    r=dict(n=n,steps=0,kick=[],speed=0.,high=0.,inside=C.Counter(),deep=0,longest=0,back=C.Counter(),jit=0,ms=[],wild=[],pile=0); run=C.Counter(); prev=[None]*n; last=[]
    for s in range(int(sec*60)):
        ns['physics_frame']+=1
        for i,b in enumerate(B):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.
            if squeeze:
                if i: b.rotation=math.atan2(B[0].z-b.z,B[0].x-b.x); f=MF*2*ST[b.horn_type_id]['accel']/ST[b.horn_type_id]['weight']*(not b.airborne_h); b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
                continue
            o=min((q for q in B if q is not b),key=lambda q:math.dist((q.x,q.z),(b.x,b.z))); drive(b,o,M[i],rng,s,tc[i],False)
        for b in B: b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        v0=[(b.vx,b.vy,b.vz) for b in B]; tc=[False]*n; T_=C.Counter(); last.append(T_); last[:]=last[-15:]; t0=T0.perf_counter()
        for i in range(n):
            for j in range(i+1,n):
                if math.dist((B[i].x,B[i].z),(B[j].x,B[j].z))<60:
                    q=[(b.vx,b.vy,b.vz) for b in(B[i],B[j])]; ns['beetle_hit'](B[i],B[j],P,None,None)
                    if q!=[(b.vx,b.vy,b.vz) for b in(B[i],B[j])]: tc[i]=tc[j]=True; T_[i,j]+=1; T_[j,i]+=1
        r['pile']+=any(sum(any(t[i,j] for t in last) for j in range(n))>1 for i in range(n))   # touched 2+ others within 1/4 s
        r['ms'].append((T0.perf_counter()-t0)*1e3); r['steps']+=1; V=[PV(b) for b in B]
        for i,b in enumerate(B):
            k=math.dist(v0[i],(b.vx,b.vy,b.vz)); r['kick'].append(k); sp=math.hypot(b.vx,b.vz); r['speed']=max(r['speed'],sp); r['high']=max(r['high'],b.air_gap)
            if sp>70: r['wild'].append((s,types[i],round(sp)))
            on=ns['physics_frame']-getattr(b,'on_back_frame',-9999)<=1; run['b',i]=run['b',i]+1 if on else 0; r['back'][i]=max(r['back'][i],run['b',i])
            d=(b.x-b.prev_x,b.z-b.prev_z) if hasattr(b,'prev_x') else None
            if d and prev[i] and math.hypot(*d)>.25 and math.hypot(*prev[i])>.25 and d[0]*prev[i][0]+d[1]*prev[i][1]<-.7*math.hypot(*d)*math.hypot(*prev[i]): r['jit']+=1
            prev[i]=d
        for i in range(n):
            for j in range(i+1,n):
                A,W=V[i],V[j]; lo,hi=np.maximum(A.min(0),W.min(0))-1,np.minimum(A.max(0),W.max(0))+1; k=0
                if (hi>lo).all():
                    A,W=A[((A>=lo)&(A<=hi)).all(1)],W[((W>=lo)&(W<=hi)).all(1)]; k=int((((A[:,None]-W[None])**2).sum(2)<.36).sum()) if len(A) and len(W) else 0
                r['inside'][k>4]+=1; r['deep']=max(r['deep'],k); run[i,j]=run[i,j]+1 if k>4 else 0; r['longest']=max(r['longest'],run[i,j])
    return r
if __name__=='__main__':
    for n,sq in((2,0),(3,0),(4,0),(3,1),(4,1)):
        R=[]; bad=[]
        for f in range(NF):
            ty=[NAMES[(f*3+i*(1+f%3)+f//8)%8] for i in range(n)]
            try: q=fight_n(ty,100+f,squeeze=sq); R.append(q); bad+=[(ty,w) for w in q['wild'][:1]]
            except Exception as e: print('ERROR',ty,repr(e)[:300])
        k=np.concatenate([q['kick'] for q in R]); ms=np.concatenate([q['ms'] for q in R]); st=sum(q['steps'] for q in R)*n; I=sum((q['inside'] for q in R),C.Counter())
        print('SQUEEZE: the others push the one in the middle' if sq else '','| one touching 2+ others: %.0f s in all (of %.0f) |'%(sum(q['pile'] for q in R)*DT,sum(q['steps'] for q in R)*DT),'%d beetles, %d fights | hardest single kick 99.9%% %.0f most %.0f | fastest: usual %.0f most %.0f | highest: usual %.1f most %.1f | inside each other %.2f%% of pair-steps, deepest %d, longest %.2f s | longest on a back %.1f s | back and forth %.2f%% of steps | hits cost usual %.1f ms, 99%% %.1f'%(n,len(R),np.percentile(k,99.9),k.max(),np.median([q['speed'] for q in R]),max(q['speed'] for q in R),np.median([q['high'] for q in R]),max(q['high'] for q in R),100*I[True]/max(1,sum(I.values())),max(q['deep'] for q in R),max(q['longest'] for q in R)*DT,max(max(q['back'].values(),default=0) for q in R)*DT,100*sum(q['jit'] for q in R)/st,np.median(ms),np.percentile(ms,99)),flush=True)
        if bad: print('    over 70:',bad)

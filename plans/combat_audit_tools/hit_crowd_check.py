# 3-4 beetles at once (bots): what is still inside each other after ALL pairs of a step are done (= what gets drawn)? Per pair: which parts, how deep, how long. Also cost per step.
# Run from repo root: python plans/combat_audit_tools/hit_crowd_check.py [seconds] [type type ...]   (first = you, default stag rhino rhino rhino)
import sys; A_=sys.argv[1:]; SEC=float(A_[0]) if A_ else 8.; WH=A_[1:] or ['stag','rhino','rhino','rhino']
sys.argv=['x','6']; s_=open('plans/combat_audit_tools/hit_clip_where.py').read().split("if __name__=='__main__'")[0]; exec(s_)
import collections as C
bhit=bh; SAME=[]   # voxels of two beetles in the same grid cell: one wipes the other in the picture
def crowd(seed,sec=SEC):
    rng=random.Random(seed); n=len(WH); B=[mk(t,16*math.cos(2*math.pi*i/n),16*math.sin(2*math.pi*i/n),math.pi+2*math.pi*i/n,5+i) for i,t in enumerate(WH)]
    ns['beetles']=B; ns['active_player_count']=n; M=[dict(next=0,aim=0.,back=False,up=0,yaw=0,hold=0.) for _ in B]; tc=[False]*n; ST_=C.Counter(); W=C.Counter(); run={}; best=0; tm=[]; deep=[]
    for s in range(int(sec*60)):
        ns['physics_frame']+=1
        for i,b in enumerate(B):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.
            o=min((q for q in B if q is not b),key=lambda q:math.dist((q.x,q.z),(b.x,b.z))); drive(b,o,M[i],rng,s,tc[i],False)
        for b in B: b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        PK={(i,j):con(B[i],B[j]) for i in range(n) for j in range(i+1,n)}; tc=[False]*n; t0=T0.perf_counter()
        for (i,j),(pk,sf,ov) in PK.items():
            if pk is not None: tc[i]=tc[j]=True
            bhit(B[i],B[j],P,pk,sf)
        tm.append(T0.perf_counter()-t0)
        V=[PV(b) for b in B]; any_=0
        for (i,j) in PK:
            d2=((V[i][:,None]-V[j][None])**2).sum(2); m=d2<.36; k=int(m.sum()); near=(d2<1.5).any(); ST_['touch']+=bool(near); any_=max(any_,k)
            run[i,j]=run.get((i,j),0)+1 if k>4 else 0; best=max(best,run[i,j])
            if near: SAME.append(len({tuple(q) for q in np.floor(V[i]+1e-6).astype(int).tolist()}&{tuple(q) for q in np.floor(V[j]+1e-6).astype(int).tolist()}))
            if k:
                ST_['in']+=1; ST_['5+']+=k>4; ST_['most']=max(ST_['most'],k); a_,b_=np.where(m); W.update(C.Counter(tuple(sorted((B[i].horn_type+' '+x,B[j].horn_type+' '+y))) for x,y in zip(labels(B[i])[a_],labels(B[j])[b_])))
    return ST_,W,best,tm
if __name__=='__main__':
    S=C.Counter(); W=C.Counter(); best=0; T=[]; most=0
    for sd in(1,2):
        a,w,b,t=crowd(sd); most=max(most,a.pop('most',0)); S+=a; W+=w; best=max(best,b); T+=t
    k=max(1,S['touch']); print(f"{' '.join(WH)}: touching pair-steps {S['touch']} | inside after the step {100*S['in']/k:.0f}% | 5+ voxels {100*S['5+']/k:.1f}% most {most} | longest 5+ in a row {best*DT:.2f} s | parts {W.most_common(5)} | cost of all pairs usual {1e3*np.median(T):.1f} ms 99% {1e3*np.percentile(T,99):.1f} most {1e3*max(T):.1f}")
    q=np.array(SAME); print(f'   voxels wiped in the picture (same grid cell as the other beetle): {100*(q>0).mean():.0f}% of touching pair-steps, 95% {np.percentile(q,95):.0f}, most {q.max()}')

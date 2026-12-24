import sys,warnings,time as TT; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
KK=float(sys.argv[3]); GR=float(sys.argv[4]); SP_=float(sys.argv[5]) if len(sys.argv)>5 else 4.
# same fights, Hit Direction 0 vs 1: turns, spin jumps, knockback, jitter, clipping
cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; t0=TT.time()
def contact(a,v):
    r=oc(a,v); SF[0]=None
    if r[0] is not None:
        A=r[1]+frac(a); V=r[2]+frac(v); sv={tuple(p) for p in r[2]}; A=A[[tuple(p) not in sv for p in r[1]]]
        d2=((A[:,None]-V[None])**2).sum(2); i,j=np.where(d2<=1.44)
        if len(i):
            cp=((A[i]+V[j])/2).mean(0); mm=[P_[((P_-cp)**2).sum(1)<16] for P_ in(A,V)]; m=[q.mean(0) for q in mm] if all(len(q) for q in mm) else [np.zeros(3)]*2; n_=m[0]-m[1]; h_=math.hypot(n_[0],n_[2]) or 1; R_=A[i]-V[j]; q_=(R_**2).sum(1); al=(R_[:,0]*n_[0]+R_[:,2]*n_[2])/h_; ok=q_<.814**2; SF[0]=[*cp,len(i),*n_,float((np.sqrt(.814**2-q_[ok]+al[ok]**2)-al[ok]).max()) if ok.any() else 0.]
            OV.append(sum(tuple(p) in sv for p in r[1]))
    return r
def bc(a,b,p,**k): return obc(a,b,p,surface=SF[0],**k)
for k in(KK,):
    P['HIT_DIRECTION']=min(k,1.); P['HIT_GRIP']=GR; P['HIT_SPIN']=SP_; P['HORN_PUSH_OVERLAP']=float(sys.argv[7]) if len(sys.argv)>7 else 1.; P['KNOCK_SLIDE']=float(sys.argv[6]); P['HIT_POWER']=float(sys.argv[8]); rng=np.random.default_rng(int(sys.argv[2])); GP=[];Q_=[];J=[];TURN=[];KB=[];OV=[];cn=0;wrong=tot=0;run=[];side=[];b0=cs.get('body_clip_steps',0);air=[]
    for m in('ram','lift','both'):
        for ta in TID:
            for i in range(3):
                ns['physics_frame']+=100; rows,a,v=fight(rng,ta,'rhino',m,72)
                if not any(r['c'] for r in rows): continue
                f=next(i for i,r in enumerate(rows) if r['c']); n_=sum(r['c'] for r in rows); cn+=n_; c_=[r['c'] for r in rows]; GP.append(sum(c_[q] and not c_[q+1] for q in range(len(c_)-1))); run.append(n_); w=[0.]+[r['w'] for r in rows]; J+=list(np.abs(np.diff(w)))
                e=rows[min(len(rows)-1,f+42)]; s=rows[max(0,f-1)]; dr=e['rot']-s['rot']; TURN.append(abs(math.degrees(dr))); KB.append(math.hypot(e['v'][0]-s['v'][0],e['v'][2]-s['v'][2])); air.append(max(r['v'][1] for r in rows))
                Q_.append(getattr(v,'knockback_cap_hit',0.)>0); h=rows[f]['info']
                if h is not None and h[1] is not None:
                    cp,nn=h; q=nn; tr=(cp[0]-s['v'][0])*-q[2]-(cp[2]-s['v'][2])*-q[0]   # nn = attacker side of the surface; push on victim is -nn
                    if abs(tr)>2 and abs(dr)>.035: tot+=1; wrong+=(dr*-tr>0) if False else (np.sign(dr)!=np.sign(-( (cp[2]-s['v'][2])*-q[0]-(cp[0]-s['v'][0])*-q[2]) ))
    import json; print(json.dumps(dict(q=[int(x) for x in Q_],gaps=GP,cn=cn,w=int(wrong),t=tot,TURN=TURN,KB=KB,air=air,J=[float(x) for x in J if x>2],OV=[int(o) for o in OV],bc=cs.get('body_clip_steps',0)-b0,run=run)))

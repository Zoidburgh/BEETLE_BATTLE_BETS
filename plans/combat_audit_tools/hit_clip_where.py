# WHERE do beetles clip, all 8 types, measured AFTER the push-apart (= what gets drawn)? Which parts, how deep, how long, did the grid see a touch?
# Mock fights (hit_chase drivers; tail / abdomen / aim swing too), touch found from the game's own _placed_voxels.
# Run from repo root: python plans/combat_audit_tools/hit_clip_where.py [seconds] [type type ...]   (all pairs that contain a named type against rhino, stag, hercules)
import sys; ARGS=sys.argv[1:]; SEC_=float(ARGS[0]) if ARGS else 6.; WHO_=ARGS[1:] or ['hercules']
src=open('plans/combat_audit_tools/hit_chase.py').read().split(chr(10)+'if __name__')[0]; sys.argv=['x','1',str(SEC_)]; exec(src)
import collections as C, copy
PV=ns['_placed_voxels']; NAMES=['rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe']; 
TID.clear(); TID.update({'rhino':0,'stag':1,'hercules':2,'scorpion':3,'atlas':4,'bombardier':5,'spider':6,'giraffe':7})
class _F(float): __getitem__=lambda s,i:float(s)
ns['generate_beetle_geometry'](horn_type='giraffe'); _pv=ns['generate_beetle_geometry']._giraffe_pivot; ns['beetle_geo']=[dict(giraffe_pivot_x=_F(_pv[0]),giraffe_pivot_y=_F(_pv[1]))]*4
def vox(b): return np.floor(PV(b)+1e-6)            # floorstep of the simulator only knows three types: use the game's voxels
def mk(t,x,z,r,c): b=ns['Beetle'](x,z,r,c); b.horn_type=t; b.horn_type_id=TID[t]; b.y=1.; b.on_ground=True; b.save_previous_state(); return b
_dr=drive
def drive(b,o,m,rng,s,touch,old):
    _dr(b,o,m,rng,s,touch,old); k=5 if b.color==5 else 6; sl=ns['_slot_of'](b); d=1-min(b.aim_damping,1.)
    if b.horn_type=='scorpion': q=max(-25.,min(20.,b.tail_rotation_angle+(-50 if m['up']>0 else 35)*d*DT)); b.tail_vel=math.radians(q-b.tail_rotation_angle)/DT; b.tail_rotation_angle=q
    for t_,arr,sp,mx,lo,at in(('spider','spider_aim',ns['SPIDER_AIM_SPEED'],ns['SPIDER_AIM_MAX'],-1.,'spider_aim_vel'),('bombardier','spray_aim',2.7,ns['SPRAY_AIM_MAX'],-1.,'spray_aim_vel')):
        if b.horn_type==t_: q=max(lo,min(0. if t_=='spider' else 1.,ns[arr][sl]+m['up']*sp*d*DT)); setattr(b,at,(q-ns[arr][sl])*mx/DT); ns[arr][sl]=q
def labels(b): return np.concatenate([[n]*len(q) for n,q in ns['_shell_parts'](b)])
def con(a,v):       # like the grid: voxels in the same cell are invisible, side by side touch
    A,V=PV(a),PV(v); CA,CV=np.floor(A+1e-6),np.floor(V+1e-6); sv={tuple(q) for q in CV}; k=np.array([tuple(q) not in sv for q in CA]); ov=int((~k).sum()); A2=A[k]
    d2=((A2[:,None]-V[None])**2).sum(2); i,j=np.where(d2<=1.44)
    if not len(i) or d2.min()>.8954**2: return (None,None,ov)   # (the game's real touch distance)
    cp=((A2[i]+V[j])/2).mean(0); m=[Q[((Q-cp)**2).sum(1)<16].mean(0) for Q in(A2,V)]; n=m[0]-m[1]; p=np.zeros(9,np.float32); p[8]=1.
    return p,np.array([*cp,len(i),*n,max(0.,1-math.sqrt(d2.min()))],np.float32),ov
LOG=[]; bh=ns['beetle_hit']; cur=['',0]
def hit(a,v,P_,pk,sf):
    r=bh(a,v,P_,pk,sf); A,V=PV(a),PV(v); d2=((A[:,None]-V[None])**2).sum(2); m=d2<.36; cur[1]+=1
    if m.any():
        i,j=np.where(m); la,lv=labels(a)[i],labels(v)[j]; q=C.Counter(tuple(sorted((a.horn_type+' '+x,v.horn_type+' '+y))) for x,y in zip(la,lv)); LOG.append((cur[0],cur[1],int(m.sum()),q.most_common(1)[0][0],pk is not None,(a.airborne_h,v.airborne_h)))
    else: LOG.append((cur[0],cur[1],0,None,pk is not None,None))
    return r
ns['beetle_hit']=hit
# THE PICTURE: halfway between the last two steps, plus the hit glide (drawn late on purpose). PIC[glide] = [steps, inside, 5+ pairs, most]
TM=[]; BIG=[]; LAST=[]; POP=[]; PIC={}; GL=(.6,0.); st8={k:([[0.]*3 for _ in range(4)],[[0.]*3 for _ in range(4)]) for k in GL}
def drawn(b,g):
    c=copy.copy(b); m=lambda p,q:p+(q-p)*.5; s=ns['_slot_of'](b)
    for k in('x','y','z','rotation','pitch','roll','horn_pitch','horn_yaw','tail_rotation_angle'): setattr(c,k,m(getattr(b,'prev_'+k),getattr(b,k)))
    X=PV(c); return X+[m(g[1][s][i],g[0][s][i]) for i in range(3)]
hit0=hit
def hit(a,v,P_,pk,sf):
    be=[ns['_hit_glide_snapshot'](b) for b in(a,v)]; t0=T0.perf_counter(); r=hit0(a,v,P_,pk,sf)
    TM.append(T0.perf_counter()-t0); b_=max(math.dist((b.x,b.y,b.z),q[:3]) for b,q in zip((a,v),be))
    if b_>1.5: BIG.append((round(b_,1),cur[0],cur[1],[tuple(np.round(np.subtract((b.x,b.y,b.z),q[:3]),1)) for b,q in zip((a,v),be)],'touch' if pk is not None else 'NO touch',(a.airborne_h,v.airborne_h),[round(math.degrees(math.hypot(b.pitch,b.roll))) for b in(a,v)],LAST[:]))
    LAST[:]=[round(math.dist((a.x,a.z),(v.x,v.z)),1),round(b_,2)]
    for b,q in zip((a,v),be): POP.append(max(0.,math.dist((b.x,b.y,b.z),q[:3])))
    for k in GL:
        ns['hit_glide'],ns['hit_glide_prev']=st8[k]; P['HIT_GLIDE']=k
        for b,q in zip((a,v),be): ns['_hit_glide_step'](b,ns['_slot_of'](b),q)
        if pk is not None or LOG[-1][2]:
            d=((drawn(a,st8[k])[:,None]-drawn(v,st8[k])[None])**2).sum(2); n=int((d<.36).sum()); q=PIC.setdefault(k,[0,0,0,0]); q[0]+=1; q[1]+=n>0; q[2]+=n>4; q[3]=max(q[3],n)
    return r
ns['beetle_hit']=hit
if __name__=='__main__':
    if WHO_==['all']: WHO_=NAMES
    for w in WHO_:
        LOG.clear(); PIC.clear(); POP.clear(); BIG.clear()
        for i,o in enumerate(('rhino','stag','hercules')): cur[0]=(w,o); cur[1]=0; fight(w,o,50+i,1)
        T=[l for l in LOG if l[4] or l[2]]; Z=[l for l in T if l[2]]; run=C.Counter(); best=0; n=0
        for p,q in zip(LOG,LOG[1:]):
            n=n+1 if q[2] and p[2] and p[0]==q[0] else 0; best=max(best,n)
        S=C.Counter(); [S.update({l[3]:l[2]}) for l in Z]
        print(f"{w:10} touching {len(T)} steps | still inside after the push {100*len(Z)/max(1,len(T)):.0f}% | 5+ pairs {100*sum(l[2]>4 for l in Z)/max(1,len(T)):.1f}% most {max([l[2] for l in Z] or [0])} | longest in a row {best*DT:.2f} s | grid saw no touch in {sum(not l[4] for l in Z)} | worst parts {S.most_common(5)}",flush=True)

        # held presses: walk into a standing one and work the horn / tail / aim up and down for 1.5 s
        LOG.clear()
        for i,(o,f) in enumerate([(o,f) for o in('rhino','hercules') for f in(0.,1.6,3.1)]):
            a,v=mk(w,-34,0.,0.,5),mk(o,0,(-3,0,3)[i%3],f,6); ns['beetles']=[a,v]; cur[0]=(w,o,f); cur[1]=0; m=dict(next=10**9,aim=0.,back=False,up=-1,yaw=0,hold=0.); rng=random.Random(i); tc=False
            for s in range(130):
                ns['physics_frame']+=1; m['up']=-1 if s%60<30 else 1
                for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.
                drive(a,v,m,rng,s,tc,False)
                for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
                pk,sf,ov=con(a,v); tc=pk is not None; hit(a,v,P,pk,sf)
        T=[l for l in LOG if l[4] or l[2]]; Z=[l for l in T if l[2]]; n=best=0; S=C.Counter(); [S.update({l[3]:l[2]}) for l in Z]
        for p,q in zip(LOG,LOG[1:]): n=n+1 if q[2] and p[2] and p[0]==q[0] else 0; best=max(best,n)
        print(f"{'':10} HELD PRESS {len(T)} steps | still inside {100*len(Z)/max(1,len(T)):.0f}% | 5+ {100*sum(l[2]>4 for l in Z)/max(1,len(T)):.1f}% most {max([l[2] for l in Z] or [0])} | longest {best*DT:.2f} s | no touch seen {sum(not l[4] for l in Z)} | {S.most_common(4)}",flush=True)
        for k,q in PIC.items(): print(f"{'':10} PICTURE, glide {k}: inside {100*q[1]/q[0]:.0f}% of {q[0]} touching steps, 5+ pairs {100*q[2]/q[0]:.1f}%, most {q[3]}",flush=True)
        z=np.array([p for p in POP if p>1e-4]); print(f"{'':10} PUSHES apart per beetle: usual {np.median(z):.2f} voxels, 95% under {np.percentile(z,95):.2f}, most {z.max():.2f}, over 0.7: {(z>.7).sum()} of {len(z)}",flush=True)
        print(f"{'':10} cost per step usual {1e3*np.median(TM):.2f} ms, 99% {1e3*np.percentile(TM,99):.2f} | biggest pushes:"); [print('            ',*x) for x in sorted(BIG,key=lambda x:-x[0])[:5]]

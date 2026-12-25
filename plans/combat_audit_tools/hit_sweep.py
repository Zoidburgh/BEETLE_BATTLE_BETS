# Horn-only sweep, body still (plans/hit_system_plan.md). Run from repo root: python plans/combat_audit_tools/hit_sweep.py
import sys,warnings; warnings.filterwarnings('ignore')
sys.argv=['x','plans/combat_audit_tools']; exec(open('plans/combat_audit_tools/sim.py').read())
YS=ns['HORN_YAW_SPEED']; NEU=0
def vox(b):
    B0,L=GEO[b.horn_type]; X=B0.copy(); m=X[:,0]>=3
    rx,ry,rz=X[m,0]-3,X[m,1]-2,X[m,2]; c,s=math.cos(b.horn_pitch),math.sin(b.horn_pitch)
    rot=((X[m,1]<5)|((X[m,1]<8)&(rx>=10))) if b.horn_type=='hercules' else np.ones(len(rx),bool)
    px=np.where(rot,rx*c-ry*s,rx); py=np.where(rot,rx*s+ry*c,ry); pz=rz.copy()
    c,s=math.cos(b.horn_yaw),math.sin(b.horn_yaw)
    if b.horn_type=='rhino': px,pz=px*c+pz*s,-px*s+pz*c
    elif b.horn_type=='stag':
        sg=np.where(rz<-.1,1,np.where(rz>.1,-1,0)); q=np.where(sg!=0,1,0); cc=np.where(q,c,1); ss=s*sg
        px,pz=px*cc+pz*ss,-px*ss+pz*cc
    else: py,pz=py*c-pz*s,py*s+pz*c
    X[m,0]=px+3; X[m,1]=rnd(py+2); X[m,2]=pz
    X=np.vstack([X,L]); c,s=math.cos(b.rotation),math.sin(b.rotation)
    x=X[:,0]*c-X[:,2]*s; z=X[:,0]*s+X[:,2]*c; y=X[:,1]
    c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c
    c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    return np.unique(np.stack([math.floor(b.x)+rnd(x),math.floor(b.y)+rnd(y),math.floor(b.z)+rnd(z)],1),axis=0)
oc=contact
def con(a,v):
    p,A0,V0,info=oc(a,v)
    if p is None: return None,None,0
    A=A0+frac(a); V=V0+frac(v); sv={tuple(q) for q in V0}; ov=sum(tuple(q) in sv for q in A0)
    A=A[[tuple(q) not in sv for q in A0]]; d2=((A[:,None]-V[None])**2).sum(2); i,j=np.where(d2<=1.44); sf=None
    if len(i):
        cp=((A[i]+V[j])/2).mean(0); m=[Q[((Q-cp)**2).sum(1)<16].mean(0) for Q in(A,V)]; n=m[0]-m[1]; h=math.hypot(n[0],n[2]) or 1
        R=A[i]-V[j]; q=(R**2).sum(1); al=(R[:,0]*n[0]+R[:,2]*n[2])/h; ok=q<.814**2
        sf=[*cp,len(i),*n,float((np.sqrt(.814**2-q[ok]+al[ok]**2)-al[ok]).max()) if ok.any() else 0.]
        t=ns['calculate_horn_tip_position'](a); tv=ns['calculate_horn_tip_position'](v)
        p[4]=1 if min(math.dist(cp,t),math.dist(cp,tv))<3.5 else 0; p[5]=p[6]=p[4]
    return p,sf,ov
def run(tv,vx,face,sgn=1,steps=75,grind=1,hold=True,ta='rhino',verb=False,mult=1):
    for k in ('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    a=mk(ta,0,0,0.,5); lim=math.radians(ST[TID[ta]]['yaw_max']); a.horn_yaw=-lim*sgn   # tip at +z for sgn=1, sweeps to -z
    z=0.
    while True:                       # slide victim up to the horn until one voxel apart
        v=mk(tv,vx,-sgn*26+sgn*z,face*1.,6)
        if oc(a,v)[3].__class__ is tuple or z>40: break
        z+=.5
    v.z-=sgn*3.0; 
    if v.z*sgn>14: return None
    ns['beetles']=[a,v]; ns['active_player_count']=2; last=0; R=[]; z0=v.z; x0=v.x; f0=v.rotation
    for s in range(steps):
        ns['physics_frame']+=1
        for b in(a,v):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']
        sp=YS*ST[a.horn_type_id]['yaw']*mult*(1-min(a.horn_yaw_damping,P['HORN_DAMPING_CAP'])); ny=max(-lim,min(lim,a.horn_yaw+sgn*sp*DT)); a.horn_yaw_velocity=0.
        if abs(ny-a.horn_yaw)>.001:
            a.horn_yaw_velocity=sgn*sp
            if last and grind:
                fx,fz=math.cos(a.rotation),math.sin(a.rotation); q=P['YAW_GRIND_PUSH']*DT; v.vx+=fx*q; v.vz+=fz*q
                v.pending_lift+=P['YAW_GRIND_LIFT']*DT; g=P['YAW_GRIND_TILT']/DT*.71; v.pitch_velocity-=fx*g; v.roll_velocity+=fz*g
        a.horn_yaw=ny
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        pk,sf,ov=con(a,v); last=pk is not None
        bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        R.append(dict(s=s,c=last,ov=ov,yaw=math.degrees(a.horn_yaw),hv=math.degrees(abs(a.horn_yaw_velocity)),side=-(v.z-z0)*sgn,fwd=v.x-x0,y=v.y,turn=math.degrees(v.rotation-f0),pit=math.degrees(v.pitch),rol=math.degrees(v.roll),ax=a.x,az=a.z*sgn,ar=math.degrees(a.rotation),tip=pk[4] if pk else 0,vs=-v.vz*sgn,vf=v.vx,cp=sf[:3] if sf else None,n=sf[4:7] if sf else None))
        if verb and (s%3==0) : r=R[-1]; print(f"{s:3} c{int(r['c'])} tip{r['tip']} ov{ov:3} yaw{r['yaw']:6.1f} hv{r['hv']:5.0f} | side{r['side']:6.2f} fwd{r['fwd']:6.2f} y{r['y']:5.2f} turn{r['turn']:6.1f} pit{r['pit']:6.1f} rol{r['rol']:6.1f} | A x{r['ax']:5.2f} side{-r['az']:5.2f} rot{r['ar']:5.1f}")
    return R
def summ(R):
    if R is None: return 'horn cannot reach'
    c=[r for r in R if r['c']]
    if not c: return 'no touch'
    e=R[-1]; y0=R[0]['y']
    return f"touch {len(c):2} steps, longest gap-free; horn {max(r['hv'] for r in R):3.0f}->{min([r['hv'] for r in c if r['hv']>0] or [0]):3.0f} deg/s end yaw {e['yaw']:5.1f} | victim side {e['side']:5.2f} fwd {e['fwd']:5.2f} up {max(r['y'] for r in R)-y0:4.2f} turn {e['turn']:6.1f} tilt {max(math.hypot(r['pit'],r['rol']) for r in R):4.1f} | rhino moved {math.hypot(e['ax'],e['az']):4.2f} turn {e['ar']:5.1f} | overlap {max(r['ov'] for r in R)}"
if __name__=='__main__':
    print('params',{k:P[k] for k in('YAW_GRIND_PUSH','YAW_GRIND_LIFT','YAW_GRIND_TILT','HORN_DAMPING_CAP','IMPULSE_MULTIPLIER')},'yaw speed deg/s',math.degrees(YS*ST[0]['yaw']))
    t=ns['calculate_horn_tip_position'](mk('rhino',0,0,0,5)); print('tip at',t)
    print('--- step by step: rhino victim side on, far part of horn'); run('rhino',14,PI/2,verb=True)
    for tv in TID:
        for fn,f in(('facing rhino',PI),('side on (sweep hits head)',PI/2),('side on (sweep hits rear)',-PI/2),('same way',0.)):
            for x in(10,15,20):
                print(f"{tv:9}{fn:27}x{x} : {summ(run(tv,x,f))}")
    print('--- left vs right mirrored'); 
    for x in(10,15,20):
        for sg in(1,-1): print(x,sg,summ(run('rhino',x,PI if x<99 else 0,sgn=sg)))
    print('--- forward/up helper off')
    for f in(PI,PI/2):
        for x in(10,15,20): print(x,summ(run('rhino',x,f,grind=0)))

import sys; sys.path.insert(0,sys.argv[1]); from h import *
P=ns['physics_params']; bc=ns.get('beetle_collision'); DT=1/60; PI=math.pi
ST=ns['BEETLE_TYPE_STATS']; TID={'rhino':0,'stag':1,'hercules':2}
rnd=lambda a:np.sign(a)*np.floor(np.abs(a)+.5)
GEO={}
for t in TID:
    g=ns['generate_beetle_geometry'](horn_type=t); legs=[v for l in g[1] for v in l]+[v for l in g[2] for v in l]
    GEO[t]=(np.array(g[0],float)[:,:3],np.array(legs,float)[:,:3])
def vox(b):
    B0,L=GEO[b.horn_type]; X=B0.copy(); m=X[:,0]>=3
    rx,ry,rz=X[m,0]-3,X[m,1]-2,X[m,2]; c,s=math.cos(b.horn_pitch),math.sin(b.horn_pitch)
    if b.horn_type=='hercules': rot=(X[m,1]<5)|((X[m,1]<8)&(rx>=10))
    else: rot=np.ones(len(rx),bool)
    px=np.where(rot,rx*c-ry*s,rx); py=np.where(rot,rx*s+ry*c,ry)
    X[m,0]=px+3; X[m,1]=rnd(py+2)
    X=np.vstack([X,L]); th=b.rotation; c,s=math.cos(th),math.sin(th)
    x=X[:,0]*c-X[:,2]*s; z=X[:,0]*s+X[:,2]*c; y=X[:,1]
    c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c
    c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    return np.unique(np.stack([math.floor(b.x)+rnd(x),math.floor(b.y)+rnd(y),math.floor(b.z)+rnd(z)],1),axis=0)
def frac(b): return np.array([b.x%1,0,b.z%1])
def contact(a,v):
    A,V=vox(a),vox(v); A=A[A[:,1]>-5]; 
    d2=((A[:,None,:]+frac(a)-V[None,:,:]-frac(v))**2).sum(2); mn=math.sqrt(d2.min())
    if mn>0.8954: return None,A,V,mn   # the game: 2 x VOXEL_RADIUS 0.407 x scale 1.1
    sv={tuple(p) for p in V}; A2=[p for p in A if tuple(p) not in sv]   # one owner per cell
    ca={(p[0],p[2]) for p in A2}; cv={(p[0],p[2]) for p in V}; sh=ca&cv
    pts=[p for p in A2 if (p[0],p[2]) in sh]+[p for p in V if (p[0],p[2]) in sh]+[(x,0.,z) for x,z in sh]
    S_=np.sum(pts,0) if pts else np.zeros(3)
    pack=[S_[0],S_[1],S_[2],len(pts),1,1,0,0,1]
    i,j=np.where(d2<1.44); cp=((A[i]+V[j])/2).mean(0)
    def out(W):
        w=W[((W-cp)**2).sum(1)<16]; return cp-w.mean(0)
    n=out(V)-out(A); n[1]=0; L=np.linalg.norm(n)
    return pack,A,V,(cp,n/L if L>.05 else None)
SPD=[]; 
def mk(t,x,z,r,c):
    b=TB(x,z,r,c); b.horn_type=t; b.horn_type_id=TID[t]; b.save_previous_state(); return b
def floorstep(b):
    low=vox(b)[:,1].min(); fs=.5; b.air_gap=max(0.,low-fs)
    if low<fs:
        b.y+=min(fs-low,1.2); b.vy=max(b.vy,0.); b.on_ground=True
    elif low<fs+.5: b.on_ground=True
    if b.airborne_h:
        if b.air_gap<=.8: b.airborne_h=False
    elif b.air_gap>1.2: b.airborne_h=True
def fight(rng,ta,tv,mode,steps=80):
    for k in ('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    th=rng.uniform(-PI,PI); br=rng.uniform(-PI,PI); off=rng.uniform(-6,6); D=float(globals().get("DD",31))
    v=mk(tv,0,0,th,6); h=br+PI
    a=mk(ta,D*math.cos(br)-off*math.sin(br),D*math.sin(br)+off*math.cos(br),h,5)
    a.forward_bonus=rng.uniform(0,1.0); hold=0; rows=[]; sp=rng.uniform(3,14); a.vx=sp*math.cos(h); a.vz=sp*math.sin(h)
    lift_start=rng.uniform(12,20); ns['beetles']=[a,v]; ns['active_player_count']=2
    for s in range(steps):
        ns['physics_frame']+=1
        for b in (a,v): b.save_previous_state(); 
        i_=P['MOMENT_OF_INERTIA_FACTOR']*16
        for b in (a,v): b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=i_*ST[b.horn_type_id]['weight']
        for b,dr in ((a,True),(v,mode=='both')):
            if dr and not b.airborne_h:
                f=120*(1+b.forward_bonus)*ST[b.horn_type_id]['accel']/ST[b.horn_type_id]['weight']; b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
        d=math.hypot(a.x-v.x,a.z-v.z); a.horn_pitch_velocity=0.
        if mode!='ram' and d<lift_start+6:
            lim=math.radians(ST[a.horn_type_id]['pitch_up']); np_=min(lim,a.horn_pitch+2*DT)
            if np_>a.horn_pitch+1e-6: a.horn_pitch_velocity=2.0
            a.horn_pitch=np_
        LOG.clear(); TB.on=True
        r0=v.rotation
        for b in (a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); 
        TB.on=False
        for b in (a,v): floorstep(b)
        pack,A,V,info=contact(a,v)
        TB.on=True
        pre=(v.angular_velocity,v.pending_yaw)
        bc(a,v,P,precomputed_collision=1 if pack else 0,precomputed_pack=pack)
        TB.on=False
        rows.append(dict(s=s,c=pack is not None,info=info,pack=pack,a=(a.x,a.y,a.z),v=(v.x,v.y,v.z),rot=v.rotation,w=v.angular_velocity,
             pv=v.pitch_velocity,rv=v.roll_velocity,p=v.pitch,r=v.roll,q=(v.pending_pitch,v.pending_roll,v.pending_yaw),log=list(LOG),air=v.airborne_h,clamp=max(abs(v.pitch_velocity),abs(v.roll_velocity))))
    return rows,a,v

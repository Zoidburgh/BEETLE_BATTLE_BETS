# Running up walls / over hills with the REAL slope block incl. the horn, real drive and pull. args: slope_speed(0/1) arena
import sys,textwrap,os
KK=float(sys.argv[1]); AR=sys.argv[2]; FIX=1.; sys.argv=['x']
exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
P=ns['physics_params']; P['SLOPE_FIXES']=FIX; DT=1/60.; ns['beetle_ball']=type('B',(),{'active':False})()
i=src.index("                    # SLOPE: smooth height + the ground's tilt under the beetle"); j=src.index("                    terrain_diag['samples'] += 1",i)
BL=compile(textwrap.dedent(src[i:j]),'block','exec'); CAP=ns['HORN_TERRAIN_MAX_TILT']
ns.setdefault('terrain_diag',{'samples':0,'ms':0.,'frames':0}); Sm=ns['terrain_sample']
G={}
for t in('rhino','hercules','stag'):
    g=ns['generate_beetle_geometry'](horn_type=t); b=np.array([q[:3] for q in g[0]],float); L=np.array([q[:3] for k in(1,2) for l in g[k] for q in l],float); G[t]=(np.vstack([b[b[:,0]<3],L]),b[b[:,0]>=3])
def clear(b,X):
    c,s=math.cos(b.rotation),math.sin(b.rotation); x,z,y=X[:,0]*c-X[:,2]*s,X[:,0]*s+X[:,2]*c,X[:,1]; c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c; c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    fx,fz=b.x+x+63.5,b.z+z+63.5; i0=np.clip(np.floor(fx).astype(int),0,126); k0=np.clip(np.floor(fz).astype(int),0,126); tx,tz=fx-i0,fz-k0; E=ns['floor_height_ext_np']; M=ns['floor_height_np']
    h=(E[i0,k0]*(1-tx)+E[i0+1,k0]*tx)*(1-tz)+(E[i0,k0+1]*(1-tx)+E[i0+1,k0+1]*tx)*tz; ok=M[i0,k0]>-500
    if ok.any(): i=np.where(ok,b.y+y-h,99.).argmin(); b._deep_at=(float(b.x+x[i]),float(b.z+z[i]))
    return float((b.y+y-h)[ok].min()) if ok.any() else 99.

P['SLOPE_SPEED']=KK; ns['floor_height_np']=np.array(sn['terrain_height_grid'](AR),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](AR,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](AR,extended='feet'),float); ns['TERRAIN_ON']=True; ns['PHYSICS_TIMESTEP']=DT

ty={'rhino':0,'stag':1,'hercules':2}
def go(t,r,ch,what,trig):
    b=ns['Beetle'](0.,0.,r,5); b.horn_type=t; b.horn_type_id=ty[t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; st=ns['BEETLE_TYPE_STATS'][ty[t]]; acc=st['accel']/st['weight']; A=[]; past=False
    for s in range(170):
        b._own_v0=(b.vx,b.vz); past=past or abs(b.z)>trig
        fwd=not(past and what in('let go','charge ends','reverse')); bon=ch if not(past and what!='keep') else 0.
        if past and what=='turn': b.rotation+=2.5*DT; bon=ch
        b.forward_bonus=bon
        if fwd or what!='let go':
            sg=1. if (fwd or what=='charge ends') else -1.
            f=sg*ns['MOVE_FORCE']*acc*(1+bon)*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        if fy<-100 or not b._ts_ok: A.append(('RIM',round(b.vy,1),round(math.hypot(b.vx,b.vz),1),round(b.y-float(Sm(b.x,b.z)),1))); break
        sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
        b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=.5*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        if s>12: A.append((b.air_gap,b.feet_off,b.airborne_h,b.y-float(Sm(b.x,b.z))))
    return A
for t in ty:
  for ch in(0.,ns['BEETLE_TYPE_STATS'][ty[t]]['charge']):
    for what in('keep','let go','charge ends','reverse','turn'):
        for trig in(24,31,36):
            if what=='keep' and trig!=24: continue
            A=go(t,1.571,ch,what,trig); rim=[a for a in A if a[0]=='RIM']; B=[a for a in A if a[0]!='RIM']
            print(f"{t:8s} charge {ch:.1f} {what:11s} at z {trig}: gap max {max(a[0] for a in B):.2f} steps>.3 {sum(a[0]>.3 for a in B):3d} thrown {sum(a[1] for a in B):3d} body above ground max {max(a[3] for a in B):.1f} {'over rim vy/speed/height '+str(rim[0][1:]) if rim else ''}")

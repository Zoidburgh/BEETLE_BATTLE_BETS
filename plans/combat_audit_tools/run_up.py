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
    return float((b.y+y-h)[ok].min()) if ok.any() else 99.

P['SLOPE_SPEED']=KK; ns['floor_height_np']=np.array(sn['terrain_height_grid'](AR),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](AR,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](AR,extended='feet'),float); ns['TERRAIN_ON']=True; ns['PHYSICS_TIMESTEP']=DT
rng=np.random.default_rng(3); A=[];ty={'rhino':0,'stag':1,'hercules':2}
for n in range(30):
    t=list(G)[n%3]; r=(1.571 if n%2 else -1.571)+rng.uniform(-.7,.7); ch=(0.,ns['BEETLE_TYPE_STATS'][ty[t]]['charge'])[n//3%2]; w=rng.uniform(-1.,1.)
    b=ns['Beetle'](rng.uniform(-12,12),0.,r,5); b.horn_type=t; b.horn_type_id=ty[t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; acc=ns['BEETLE_TYPE_STATS'][ty[t]]['accel']/ns['BEETLE_TYPE_STATS'][ty[t]]['weight']
    for s in range(150):
        b._own_v0=(b.vx,b.vz)
        if s>60: b.rotation+=w*1.5*DT
        if s%50<38:
            f=ns['MOVE_FORCE']*acc*(1+ch)*(0. if b.airborne_h else 1.)*(ns['_air_grip'](b)); b.forward_bonus=ch; b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        if fy<-100 or math.hypot(b.x,b.z)>36 or not b._ts_ok: break
        sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
        b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns.get('_ground_rise'); b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=.5*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        if s>12: A.append((b.air_gap,b.feet_off,b.airborne_h))
A=np.array(A,float); print(f'{AR} slope speed {KK:.0f}: {len(A)} steps | off the ground (> .3) {100*(A[:,0]>.3).mean():.1f}% | counted as thrown (no grip) {100*A[:,1].mean():.1f}% | "in the air" {100*A[:,2].mean():.1f}% | biggest gap {A[:,0].max():.1f}')

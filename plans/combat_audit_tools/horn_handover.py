# Horn vs ground on slopes: the REAL per-step slope block (cut from beetle_physics.py), real update_physics, real shapes, random tilt knocks.
# 4th argument 'run' = no knocks, beetles run and turn over the hills instead.
# Reports one-step tilt snaps, how far the ground carries a beetle up, and how deep the horn sits in the ground. BP_SRC picks another source.
import sys,textwrap,os
FIX=float((sys.argv[1:2] or ['1'])[0]); N=int((sys.argv[2:3] or ['24'])[0]); SEED=int((sys.argv[3:4] or ['1'])[0]); RUN=(sys.argv[4:5] or [''])[0]=='run'; sys.argv=['x']
exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
ns['simulation'].CURRENT_ARENA=''; P=ns['physics_params']; P['SLOPE_FIXES']=FIX; DT=1/60.; ns['beetle_ball']=type('B',(),{'active':False})()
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
random.seed(SEED); rng=np.random.default_rng(SEED); snaps=[];lifts=[];deep=[];tips=[];ex=[];real=[]
for a in('crater','koth','saddle'):
    ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True; cells=np.argwhere(ns['floor_height_np']>-500); cells=cells[np.hypot(cells[:,0]-63.5,cells[:,1]-63.5)<27]
    for n in range(N):
        t=list(G)[n%3]; c=cells[rng.integers(len(cells))]; b=ns['Beetle'](float(c[0]-63.5),float(c[1]-63.5),rng.uniform(-3.1,3.1),5); b.horn_type=t; b.horn_type_id={'rhino':0,'stag':1,'hercules':2}[t]; b.on_ground=True; b.active=True; b.y=float(Sm(b.x,b.z))+2.; up=0.; real.append(0.)
        for s in range(75):
            if RUN: b.rotation+=.03*math.sin(s*.07+n); b.vx,b.vz=16*math.cos(b.rotation),16*math.sin(b.rotation)
            elif s==20:
                w=rng.uniform(0,6.283); k=rng.uniform(4,14); b.pending_pitch+=k*math.cos(w)*1.6; b.pending_roll+=k*math.sin(w)*1.6; d=rng.uniform(0,6.283); v=rng.uniform(0,14); b.vx+=v*math.cos(d); b.vz+=v*math.sin(d); b.vy=max(b.vy,rng.choice([0.,0.,8.,16.])); b.knockback_timer=.7; b.knock_dir=(math.cos(d),math.sin(d))
            b.update_physics(DT); p0,r0=b.pitch,b.roll; base0=getattr(b,'_b0',None)
            ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
            if fy<-100: break
            gx,gz=b.slope_gx,b.slope_gz; b._b0=(math.atan(gx),-math.atan(gz)); sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.
            body,horn=clear(b,G[t][0]),clear(b,G[t][1]); counted=hit>CAP; low=min(body,horn) if counted else body
            b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); ns['_update_feet_off'](b,True)
            b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
            if s>=20 and base0:
                turn=math.degrees(max(abs(b.pitch-p0-(b._b0[0]-base0[0])),abs(b.roll-r0-(b._b0[1]-base0[1])))); snaps.append(turn); deep.append(max(0.,.5-horn)); tips.append(math.degrees(hit))
                if turn>12: ex.append((a,t,n,s,round(turn),round(math.degrees(hit))))
            if low<.5:
                q=min(.5-low,1.2); b.y+=q; up=up+q if q>=1.19 else 0.; b.vy=max(b.vy,0.); b.on_ground=True
            else: up=0.
            if s>=20: lifts.append(up); real[-1]=max(real[-1],math.degrees(math.hypot(b.pitch-b._b0[0],b.roll-b._b0[1])))
sn_,li,de=np.array(snaps),np.array(lifts),np.array(deep)
print(f'fix={FIX:.0f} steps {len(sn_)} | tilt turned by the ground in one step: over 12 deg {(sn_>12).sum()}, over 25 deg {(sn_>25).sum()}, max {sn_.max():.0f} | carried up at full speed over 3 voxels: {(li>3).sum()} steps, max {li.max():.1f} | horn deeper than 1.5 voxels: {100*(de>1.5).mean():.1f}% of steps, max {de.max():.1f} | peak tip mean {np.mean(tips):.0f} max {max(tips):.0f} deg'); print(f'  real tilt from the slope, peak per beetle: mean {np.mean(real):.0f}, p90 {np.percentile(real,90):.0f}, max {max(real):.0f} deg | step-to-step tilt wobble mean {sn_.mean():.2f}',ex[:4])

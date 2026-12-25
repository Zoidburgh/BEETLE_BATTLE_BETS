# Slope speed (_ground_rise): downhill, crests and real arenas, real update_physics + support + grip rules, the floor block's contact rule.
import sys; sys.argv=['x']; exec(open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0])
P=ns['physics_params']; DT=1/60.; ns['beetle_ball']=type('B',(),{'active':False})(); TS=ns['terrain_support']; Sm=ns['terrain_sample']; g=ns['generate_beetle_geometry'](horn_type='rhino')
b0=np.array([q[:3] for q in g[0]],float); X=np.vstack([b0[b0[:,0]<3],np.array([q[:3] for k in(1,2) for l in g[k] for q in l],float)])
def field(h): ns['floor_height_np']=h; ns['floor_height_ext_np']=h; ns['TERRAIN_ON']=True
def clear(b):
    c,s=math.cos(b.rotation),math.sin(b.rotation); x,z,y=X[:,0]*c-X[:,2]*s,X[:,0]*s+X[:,2]*c,X[:,1]; c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c; c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    fx,fz=b.x+x+63.5,b.z+z+63.5; i=np.clip(np.floor(fx).astype(int),0,126); k=np.clip(np.floor(fz).astype(int),0,126); u,w=fx-i,fz-k; E=ns['floor_height_ext_np']; M=ns['floor_height_np']; h=(E[i,k]*(1-u)+E[i+1,k]*u)*(1-w)+(E[i,k+1]*(1-u)+E[i+1,k+1]*u)*w; ok=M[i,k]>-500
    return float((b.y+y-h)[ok].min()) if ok.any() else 99.
def new(x,z,r):
    b=ns['Beetle'](x,z,r,5); b.horn_type='rhino'; b.horn_type_id=0; b.on_ground=True; b.y=float(Sm(x,z))+1.2; return b
def step(b,hold,turn=0.):
    b.rotation+=turn; b.forward_bonus=1.5
    if hold and not b.airborne_h: b.vx,b.vz=hold*math.cos(b.rotation),hold*math.sin(b.rotation)
    b.update_physics(DT)
    if ns.get('_legs_on_slope') and hasattr(b,'_own_v0'): ns['_legs_on_slope'](b,DT)
    s=TS(b)
    if s is None: return False
    b._stood_gx,b._stood_gz=s[1],s[2]
    b.slope_gx,b.slope_gz=s[1],s[2]; p,q=math.atan(s[1]),-math.atan(s[2]); f=getattr(b,'_f',(p,q)); b.pitch+=p-f[0]; b.roll+=q-f[1]; b._f=(p,q); b.slope_pitch,b.slope_roll=p,q
    c=clear(b); b.air_gap=max(0.,c-.5); b.ground_vy=ns['_ground_rise'](b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
    if c<.5: b.y+=min(.5-c,1.2); b.vy=max(b.vy,ns['_ground_rise'](b)); b.on_ground=True
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2; b.feet_y=c; return True
if __name__=='__main__':
    xs=np.arange(128)-63.5
    print('DOWNHILL held speed: % steps in the air (old -> new), biggest gap')
    for d in(20,30,45,60):
        for v in(12.5,31):
            o=[]
            for k in(0.,1.):
                P['SLOPE_SPEED']=k; m=math.tan(math.radians(d)); field(np.repeat((-(xs)*m)[:,None],128,1)); b=new(-45.,0.,0.); a=[];gp=[]
                for s_ in range(int(80/v*60)): step(b,v); a.append(b.airborne_h); gp.append(b.air_gap)
                o.append((100*np.mean(a[10:]),max(gp[10:])))
            print(f'  {d} deg at {v}: {o[0][0]:.0f}% -> {o[1][0]:.0f}% | gap {o[0][1]:.1f} -> {o[1][1]:.1f}')
    print('CREST slope then flat top: hop height / distance in the air (old -> new)')
    for d in(20,30,45):
        for v in(8,12.5,20,31):
            o=[]
            for k in(0.,1.):
                P['SLOPE_SPEED']=k; m=math.tan(math.radians(d)); field(np.repeat((np.minimum(xs,0.)*m)[:,None],128,1)); b=new(-30.,0.,0.); h=0.; L=0.
                for s_ in range(int(70/v*60)):
                    if b.x<45: step(b,v)
                    if b.x>-2: h=max(h,b.air_gap); L+=v*DT*(b.air_gap>.1)
                o.append((h,L))
            print(f'  {d} deg at {v}: {o[0][0]:.1f} / {o[0][1]:.0f} -> {o[1][0]:.1f} / {o[1][1]:.0f}')
    print('REAL ARENAS running + turning: % in the air, % grip lost, highest gap (old -> new)')
    for a in('crater','koth','dunes','ridge','saddle','funnel','halfpipe'):
        h=np.array(sn['terrain_height_grid'](a),float)
        for v in(12.5,28):
            o=[]
            for k in(0.,1.):
                P['SLOPE_SPEED']=k; ns['floor_height_np']=h; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['TERRAIN_ON']=True; rng=np.random.default_rng(5); A=[];F=[];H=0.
                for n in range(10):
                    r,w=rng.uniform(0,28),rng.uniform(0,6.28); b=new(r*math.cos(w),r*math.sin(w),rng.uniform(0,6.28))
                    for s_ in range(100):
                        if math.hypot(b.x,b.z)>33 or not step(b,v,.03*math.sin(s_*.05+n)): break
                        if s_>15: A.append(b.airborne_h); F.append(ns['_air_grip'](b)<.5); H=max(H,b.air_gap)
                o.append((100*np.mean(A or [0]),100*np.mean(F or [0]),H))
            print(f'  {a:9s}{v}: air {o[0][0]:.0f} -> {o[1][0]:.0f}% | grip lost {o[0][1]:.0f} -> {o[1][1]:.0f}% | gap {o[0][2]:.1f} -> {o[1][2]:.1f}')

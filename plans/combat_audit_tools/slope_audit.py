# Slope audit with the real update_physics + the floor block's contact rule on a straight slope.
import sys; sys.argv=['x']; sys.path.insert(0,'plans/combat_audit_tools'); from h import *
P=ns['physics_params']; DT=1/60.; G=P['GRAVITY']
def new(deg):
    ns['TERRAIN_ON']=False; b=ns['Beetle'](0.,1.,0.,5); ns['TERRAIN_ON']=True; b.horn_type='rhino'; b.horn_type_id=0
    m=math.tan(math.radians(deg)); b.slope_gx=m; b.slope_pitch=b.pitch=math.atan(m); b.slope_roll=b.roll=0.; b._ts_ok=True; b.x=0.; b.y=0.; b.vx=b.vy=b.vz=0.; b.air_gap=0.; b.on_ground=True; b.airborne_h=False; b.rotation=0.; b.forward_bonus=0.
    return b,m
def floor(b,m,pull=True):
    gap=b.y-m*b.x; b.air_gap=max(0.,gap)
    if b.air_gap<=.5 and pull: b.vx-=m*P['SLOPE_GRAVITY']*G*DT
    if gap<0:
        b.y+=min(-gap,1.2); b.vy=max(b.vy,0.)
    b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
print('A. same tilt knock, how far it tips from the ground (deg), nose up / nose down')
for d in(0,15,30,45,60):
    o=[]
    for s in(1,-1):
        b,m=new(d); b.pitch_velocity=8.*s; pk=0
        if d==0: ns['TERRAIN_ON']=False; b._ts_ok=False
        for q in range(60): b.vx=0.; b.x=0.; b.update_physics(DT); floor(b,m,False); pk=max(pk,abs(b.pitch-b.slope_pitch))
        o.append(math.degrees(pk))
    print(f'   {d} deg slope: {o[0]:.0f} / {o[1]:.0f}')
print('B. standing still, no keys: slide speed downhill'); 
for d in(10,20,30,45,60,68):
    b,m=new(d)
    for q in range(120): b.update_physics(DT); floor(b,m)
    print(f'   {d} deg: {abs(b.vx):.1f} | pull / real gravity along a slope {P["SLOPE_GRAVITY"]*(1+m*m):.1f}x')
print('C. running downhill at held speed: biggest gap, % of steps with the downhill pull off, % "in the air"')
for d in(20,30,45,60):
    for v in(12.5,20,31):
        b,m=new(-d); g=[];off=0;air=0
        for q in range(240):
            b.forward_bonus=1.5; b.vx=v; b.update_physics(DT); b.vx=v; floor(b,m); g.append(b.air_gap); off+=b.air_gap>.5; air+=b.airborne_h
        print(f'   {d} deg at {v}: gap {max(g):.1f}, pull off {off/2.4:.0f}%, air {air/2.4:.0f}%')
try:
    t=open('plans/combat_audit_tools/edge_feet_check.py').read().split('TS,TF=')[0]; exec(t)
    for a in sn['TERRAIN_PROTOTYPES']:
        g=np.array(sn['terrain_height_grid'](a),float); ok=g>-500; gx=np.zeros_like(g); gz=np.zeros_like(g)
        gx[1:-1]=(g[2:]-g[:-2])/2; gz[:,1:-1]=(g[:,2:]-g[:,:-2])/2; In=ok.copy(); In[1:-1,1:-1]=ok[1:-1,1:-1]&ok[2:,1:-1]&ok[:-2,1:-1]&ok[1:-1,2:]&ok[1:-1,:-2]; s=np.degrees(np.arctan(np.hypot(gx,gz)))[In]
        print(f'D. {a:10s} lowest ground {g[ok].min():.1f} highest {g[ok].max():.1f} | area steeper than 17/27/45 deg: {100*(s>17).mean():.0f}/{100*(s>27).mean():.0f}/{100*(s>45).mean():.0f}%')
except Exception as e: print('D failed',repr(e))

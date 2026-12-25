# Leg strength + real climbing speed (real update_physics, slope held under the beetle), SLOPE_LEGS 0 (old) vs 1.
import sys; sys.argv=['x']; sys.path.insert(0,'plans/combat_audit_tools'); from h import *
P=ns['physics_params']; DT=1/60.; ns.update(TERRAIN_ON=True)
st,fl=P['TILT_DRIVE_START'],P['TILT_DRIVE_FLOOR']
def push(b):
    f=ns['_knock_tilt_frac'](b); t=min(max(0,f-st)/(1-st),1); return 1+(fl-1)*t
def run(deg,sgn,k,hit=0.,terr=True,bonus=0.):
    P['SLOPE_LEGS']=k; ns['TERRAIN_ON']=False; b=ns['Beetle'](0.,1.,0.,5); ns['TERRAIN_ON']=terr; b.horn_type='rhino'; b.horn_type_id=0; a=math.radians(deg)*sgn; m=math.tan(a)
    b.slope_pitch=a; b.slope_roll=0.; b.slope_gx=m; b._ts_ok=terr; ps=None
    for s in range(150):
        b.pitch=a+math.radians(hit); b.roll=0.; b.y=1.; b.vy=0.; b.air_gap=0.; b.on_ground=True; b.forward_bonus=bonus; b.rotation=0.
        d=push(b); ps=d if ps is None else ps
        b.apply_force(ns['MOVE_FORCE']*d*(1+bonus),0.,DT); b.update_physics(DT)
        b.vx-=m*P['SLOPE_GRAVITY']*P['GRAVITY']*DT
    return ps,b.vx
print('same on flat ground, any tilt:',all(run(0,1,0,h)==run(0,1,1,h) for h in(0,10,25,50,80)))
for d in(10,18,30,45,55,68):
    o,n=run(d,1,0),run(d,1,1); od,nd=run(d,-1,0),run(d,-1,1)
    print(f'{d:2d} deg | push old {o[0]:.2f} new {n[0]:.2f} | speed uphill old {o[1]:6.1f} new {n[1]:6.1f} | downhill old {od[1]:5.1f} new {nd[1]:5.1f} | knocked 45 more: new push {run(d,1,1,45)[0]:.2f}')
    print('         full charge: uphill old %.1f new %.1f | downhill old %.1f new %.1f'%tuple(run(d,g,k,bonus=1.5)[1] for g in(1,-1) for k in(0,1)))

# TAIL / ABDOMEN / SPRAY AIM swing into a standing rhino: does only that weapon slow down, like a horn? Touch point = the weapon's fastest voxel,
# direction = straight against its motion, or flat against a side. Run from repo root: python plans/combat_audit_tools/hit_weapon_check.py
import sys; exec(open('plans/combat_audit_tools/hit_surface_speed.py').read().split('# ---- the drawing itself')[0])
ns.setdefault('network_manager',None); P['HIT_SYSTEM']=1; ns['_move_apart']=ns['_way_out']=ns['_touch_direction']=lambda *a,**k:None
def mk_(t,x,c): b=ns['Beetle'](x,0.,0.,c); b.horn_type=t; b.horn_type_id=TID[t]; b.y=1.; b.on_ground=True; b.air_gap=.5; b.airborne_h=False; return b
for t,rate,full in(('scorpion','tail_vel',math.radians(50)),('spider','spider_aim_vel',ns['SPIDER_AIM_SPEED']*ns['SPIDER_AIM_MAX']),('bombardier','spray_aim_vel',2.7*ns['SPRAY_AIM_MAX']),('rhino','horn_pitch_velocity',2.)):
    for sg,flat in((1,0),(-1,0),(1,1),(-1,1)):
        a=mk_(t,0.,5); ns['beetles']=[a]; setattr(a,rate,sg*full); X=ns['_placed_voxels'](a); U=[ns['_surface_speed'](a,*map(float,x)) for x in X]; k=max(range(len(U)),key=lambda i:math.hypot(*U[i][:3])); u=np.array(U[k][:3]); c=X[k]
        v=mk_('rhino',float(c[0]),6); v.z=float(c[2]); ns['beetles']=[a,v]; n=-u/np.linalg.norm(u)
        if flat: n=np.array([-math.copysign(1.,u[0]),0.,0.])      # pressed against a wall of shell
        ns['beetle_hit'](a,v,P,np.array([0]*8+[1],dtype=np.float32),np.array([*c,4,*n,.2],dtype=np.float32))
        print(f"{t:10} {'against' if flat else 'along  '} {'+' if sg>0 else '-'} fastest bit {U[k][3]:8} forward {u[0]:6.1f} up {u[1]:6.1f} | weapon brake {a.aim_damping:.2f} horn brake {a.horn_pitch_damping:.2f} | victim gets up {v.vy:5.1f} forward {v.vx:5.1f}")

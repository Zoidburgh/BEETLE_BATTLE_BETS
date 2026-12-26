# SPAWN WIND (respawn downwash) on a beetle standing nearby, old and new hit system. Run from repo root.
import sys,re,textwrap; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None)
S=open(__import__('os').environ.get('BP_SRC','beetle_physics.py'),encoding='utf-8').read()
i=S.index("        def _downwash_push_others(slot, strength):"); f=textwrap.dedent(S[i:S.index("        # ANCHORED DESCENT pin",i)])
for l in re.findall(r"^(?:DOWNWASH|SPAWN_WIND)_\w+ = [\d.]+",S,re.M): exec(l,ns)
ns['physics_params']=P; exec(f,ns); ns['downwash_x']=[0.]*4; ns['downwash_z']=[0.]*4
def wind(t,new,d,face,prev,secs=4.):
    P['HIT_SYSTEM']=new; o=mk(t,30,30,0.,5); v=mk(t,d,0,face,6); ns['beetles']=[o,v]; ns['active_player_count']=2
    if prev: v.hit_rock=True; v.angular_velocity=3.; v.knockback_timer=.7
    m=dict(feet=0.,tilt=0.,dist=0.,spin=0.,spd=0.,out=0); y=15.; vy=0.; fade=0.
    for s in range(int(secs/DT)):
        v.save_previous_state(); v.moment_of_inertia=v.pitch_inertia=v.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[v.horn_type_id]['weight']; v.turn_input_rate=0.
        r0=v.rotation; v.rotation+=v.angular_velocity*DT; v.update_physics(DT); floorstep(v)
        if fade>0: fade-=DT; st=max(0,fade)/ns['DOWNWASH_FADE_TIME']
        elif y>-90: vy-=P['GRAVITY']*DT; vy=max(vy,-20); y+=vy*DT; st=max(ns['DOWNWASH_MIN_STRENGTH'],1-(y-.5)/14.5); 
        else: st=0
        if y<2 and y>-90: fade=ns['DOWNWASH_FADE_TIME']; y=-99
        if st>0: ns['_downwash_push_others'](0,st)
        m['feet']=max(m['feet'],v.air_gap-.5); m['tilt']=max(m['tilt'],math.degrees(math.hypot(v.pitch,v.roll))); m['dist']=max(m['dist'],math.hypot(v.x-d,v.z)); m['spin']+=abs(v.rotation-r0); m['spd']=max(m['spd'],math.hypot(v.vx,v.vz)); m['out']+=v.airborne_h or math.hypot(v.pitch,v.roll)>.35
    return m
if __name__=='__main__':
    for prev in(0,1):
        for new in(0,1):
            q=[wind(t,new,d,f,prev) for t in TID for d in(4.,10.,18.) for f in(0.,1.6,3.1)]; g=lambda k:np.array([x[k] for x in q],float)
            print(('just hit ' if prev else 'untouched'),('NEW' if new else 'OLD'),f"feet usual {np.median(g('feet')):.1f} most {g('feet').max():.1f} | tilt {np.median(g('tilt')):.0f} most {g('tilt').max():.0f} | pushed {np.median(g('dist')):.0f} most {g('dist').max():.0f} voxels | speed {np.median(g('spd')):.0f} | turned {np.degrees(np.median(g('spin'))):.0f} deg | off balance {np.median(g('out'))*DT:.1f} s",flush=True)

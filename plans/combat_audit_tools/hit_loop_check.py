# FEEDBACK LOOP: after a lift, does the LIFTER go up too, and do both keep pushing each other up? One keeps walking + raising, victim is passive.
# Run from repo root: python plans/combat_audit_tools/hit_loop_check.py
import sys; ARGS=sys.argv[1:]; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None); P['HIT_SYSTEM']=1; TR=False
def lift(t,tv,face,off):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'): ns[k].clear()
    st=ST[TID[t]]; a=mk(t,-30,off,0.,5); v=mk(tv,0,0,face,6); a.horn_pitch=math.radians(st['pitch_dn']); ns['beetles']=[a,v]; ns['active_player_count']=2; first=None; m=dict(af=0.,vf=0.,both=0,upA=0.,upV=0.,nA=0,nV=0,late=0.)
    for s in range(200):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.
        if not a.airborne_h: a.apply_force(120*st['accel']/st['weight'],0,DT)
        a.horn_pitch_velocity=0.
        if first is not None and s>=first+3:
            q=min(math.radians(st['pitch_up']),a.horn_pitch+2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP']))*DT); a.horn_pitch_velocity=(q-a.horn_pitch)/DT; a.horn_pitch=q
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        pk,sf,o=con(a,v); first=s if pk and first is None else first; y=(a.vy,v.vy); ns['beetle_hit'](a,v,P,pk,sf)
        for b,k,z in((a,'A',y[0]),(v,'V',y[1])):
            g=b.vy-z; m['up'+k]+=max(0,g); m['n'+k]+=g>3
        if first is not None and s>first+20: m['late']+=max(0,v.vy-y[1])+max(0,a.vy-y[0])
        if TR and first is not None and s<first+70 and (abs(a.vy-y[0])>1 or abs(v.vy-y[1])>1): print(f"   {s-first:3} horn {a.horn_pitch_velocity:.1f} A y {a.y:4.1f} vy {y[0]:5.1f}->{a.vy:5.1f} | V y {v.y:4.1f} vy {y[1]:5.1f}->{v.vy:5.1f} tiltrate {math.hypot(v.pitch_velocity,v.roll_velocity):.1f}")
        m['af']=max(m['af'],a.air_gap-.5); m['vf']=max(m['vf'],v.air_gap-.5); m['both']+=a.airborne_h and v.airborne_h
    return m
if __name__=='__main__':
    for t in TID:
        q=[lift(t,tv,f,o) for tv in('rhino',) for f in(PI,PI-.5,.3) for o in(-2,2)]; g=lambda k:np.array([x[k] for x in q],float)
        print(f"{t:9} feet off floor, usual / most: LIFTER {np.median(g('af')):.0f} / {g('af').max():.0f}  VICTIM {np.median(g('vf')):.0f} / {g('vf').max():.0f} | up speed handed out: LIFTER {g('upA').mean():.0f} VICTIM {g('upV').mean():.0f}, of that later than 1/3 s {g('late').mean():.0f} | hard up-kicks LIFTER {g('nA').mean():.1f} VICTIM {g('nV').mean():.1f} | both in the air {g('both').mean()*DT:.2f} s",flush=True)
    if len(ARGS)>0: TR=True; print('one rhino lift'); lift('rhino','rhino',PI,2)

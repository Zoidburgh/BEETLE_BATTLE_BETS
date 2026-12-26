# How far do off-center hits TURN the victim, old against new? spin given = sum of what the hits added, turned = what is left of it on screen.
# Run from repo root: python plans/combat_audit_tools/hit_turn_check.py
import sys; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
def charge(t,face,off,new,full):
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    st=ST[TID[t]]; a=mk(t,-34,off,0.,5); v=mk('rhino',0,0,face,6)
    for b in(a,v): b.horn_pitch={'rhino':ns['HORN_DEFAULT_PITCH'],'stag':ns['HORN_DEFAULT_PITCH_STAG'],'hercules':ns['HORN_DEFAULT_PITCH_HERCULES']}[b.horn_type]; b.turn_input_rate=0.
    a.forward_bonus=st['charge']*full; a.vx=P['FORWARD_SPEED']*st['fwd']*(1+a.forward_bonus); ns['beetles']=[a,v]; ns['active_player_count']=2; first=None; sp=0.; mx=0.; n=0; arm=None
    for s in range(150):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']
        if first is None or s-first<20: a.apply_force(120*(1+a.forward_bonus)*st['accel']/st['weight'],0,DT)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        pk,sf,o=con(a,v)
        if pk and first is None: first=s
        w=v.angular_velocity
        if new: ns['beetle_hit'](a,v,P,pk,sf)
        else: bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        sp+=v.angular_velocity-w; mx=max(mx,abs(v.angular_velocity)); n+=pk is not None
    return None if first is None else (abs(math.degrees(v.rotation-face)),abs(sp),mx,n)
if __name__=='__main__':
    for t in TID:
        for full in(0.,1.):
            for new in(0,1):
                q=[r for r in(charge(t,f,o,new,full) for f in(0.,PI/2,PI,-PI/2) for o in(-10,-7,7,10)) if r]; m=np.mean(q,0)
                print(f"{t:9}{'full charge' if full else 'walk':12}{'NEW' if new else 'old'} turned {m[0]:5.1f} deg (most {max(r[0] for r in q):5.1f}) | spin given {m[1]:5.2f} rad/s, fastest {m[2]:5.2f} | steps touching {m[3]:.0f}",flush=True)

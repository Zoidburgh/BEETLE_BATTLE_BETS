# Who reacts more, the one who hits or the one who gets hit? Same weight (rhino on rhino), new rule. Victim stands still.
# back = speed change against own motion right at the hits, turned = turn that the player did not steer.
# Run from repo root: python plans/combat_audit_tools/hit_recoil_check.py [new|old|both|brace]
import sys; WH=(sys.argv[1:] or ['new'])[0]; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None)
def play(mode,face,off,new,sg=1,steps=60):
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    P['HIT_SYSTEM']=new; st=ST[0]; full=mode=='charge'; turn=mode in('turn','walk + turn'); walk=mode!='turn'
    a=mk('rhino',0,0,0.,5); v=mk('rhino',0,0,face,6); a.horn_pitch=v.horn_pitch=ns['HORN_DEFAULT_PITCH']
    if turn: v.x,v.z=19*math.cos(1.1),19*sg*math.sin(1.1)
    else: v.x,v.z=36.,off
    a.forward_bonus=st['charge'] if full else 0.
    if walk: a.vx=P['FORWARD_SPEED']*st['fwd']*(1+a.forward_bonus)
    ns['beetles']=[a,v]; ns['active_player_count']=2; first=None; steer=0.; r=[0.,0.,0.,0.]
    for s in range(150):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*st['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85
        if turn: w=sg*RS*st['turn']*(1. if walk else 1.3)*(1. if not a.in_horn_collision else P.get('HORN_LOCK_TURN_FACTOR',.35)+(1-P.get('HORN_LOCK_TURN_FACTOR',.35))*(1-min(1.,getattr(a,'horn_engagement',0.)))); a.rotation+=w*DT; a.turn_input_rate=w; steer+=w*DT
        if walk: f=120*(1+a.forward_bonus)*st['accel']/st['weight']; a.apply_force(f*math.cos(a.rotation),f*math.sin(a.rotation),DT)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        pk,sf,o=con(a,v)
        if pk and first is None: first=s; p0=(v.x,v.z); r0=a.rotation-steer; f0=v.rotation
        q=[(b.vx,b.vz) for b in(a,v)]
        if new: ns['beetle_hit'](a,v,P,pk,sf)
        else: bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        for i,b in enumerate((a,v)): r[i]+=math.hypot(b.vx-q[i][0],b.vz-q[i][1])
        if first is not None and s-first>=steps: break
    if first is None: return None
    return r[0],r[1],abs(math.degrees(a.rotation-steer-r0)),abs(math.degrees(v.rotation-f0)),math.hypot(v.x-p0[0],v.z-p0[1])
if __name__=='__main__':
    for mode in('walk','charge','turn','walk + turn'):
        for new,ft in {'new':((1,None),),'old':((0,None),),'both':((0,None),(1,None)),'brace':((1,0.),(1,.7))}[WH]:
            if ft is not None: P['NEW_FOOTING']=ft
            q=[r for r in(play(mode,f,o,new,1 if o>0 else -1) for f in(0.,PI/2,PI,-PI/2) for o in(-6,4)) if r]; m=np.mean(q,0)
            print(f"{mode:12}{'NEW' if new else 'old'}{'' if ft is None else ' bracing %.1f'%ft} | speed knocked about: YOU {m[0]:5.1f}  THEM {m[1]:5.1f} | turned by the hits: YOU {m[2]:5.1f} deg  THEM {m[3]:5.1f} deg | they move {m[4]:4.1f} | you turned more in {sum(x[2]>x[3] for x in q)}/{len(q)}",flush=True)

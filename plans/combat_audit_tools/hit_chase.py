# S4+: MOCK FIGHTS. Both beetles chase, charge, turn and work the horn all the time (not single staged hits). Old against new.
# Flat endless floor, no edge. Simple drivers, not people: shows juggling, sticking, runaway speeds; NOT how it feels.
# Run from repo root: python plans/combat_audit_tools/hit_chase.py [fights per pair] [seconds]
import sys; N=int((sys.argv[1:] or ['2'])[0]); SEC=float((sys.argv[2:] or ['8'])[0]); sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
def drive(b,o,m,rng,s,touch,old):
    st=ST[TID[b.horn_type]]; ok=not b.airborne_h; k=math.hypot(b.pitch,b.roll)/(PI/2)
    if s>=m['next']:                                   # new idea every 0.3-1.2 s
        m['next']=s+int(rng.uniform(18,72)); m['aim']=rng.uniform(-.5,.5); m['back']=rng.random()<.12; m['up']=rng.choice((1,1,-1,0)); m['yaw']=rng.choice((1,-1,0))
    e=(math.atan2(o.z-b.z,o.x-b.x)+m['aim']-b.rotation+PI)%(2*PI)-PI; t=0 if abs(e)<.08 else (1 if e>0 else -1)
    go_=not m['back'] and abs(e)<1.2; m['hold']=m['hold']+DT if go_ and ok else 0.
    b.forward_bonus=min(st['charge'],m['hold']/max(.1,P.get('SPEED_RAMP_TIME',2.)*st['ramp_time'])*st['charge']); b.air_no_traction=not ok
    w=t*RS*st['turn']*(1. if go_ else 1.3)*(1. if not b.in_horn_collision else P.get('HORN_LOCK_TURN_FACTOR',.35)+(1-P.get('HORN_LOCK_TURN_FACTOR',.35))*(1-min(1.,getattr(b,'horn_engagement',0.)))); b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.rotation+=w*DT; b.turn_input_rate=w
    f=1. if ok else max(0.,1-(b.air_gap-1)/1.5); f*=1-min(1,max(0,(k-.2)/.8))
    f*=MF*(1+b.forward_bonus)*st['accel']/st['weight']*(1 if go_ else -.8 if m['back'] else 0); b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
    b.horn_pitch_velocity=b.horn_yaw_velocity=0.
    q=min(math.radians(st['pitch_up']),max(math.radians(st['pitch_dn']),b.horn_pitch+m['up']*2.*st['tilt']*(1-min(b.horn_pitch_damping,P['HORN_DAMPING_CAP']))*DT)); b.horn_pitch_velocity=(q-b.horn_pitch)/DT; b.horn_pitch=q
    q=min(math.radians(st['yaw_max']),max(math.radians(st['yaw_min']),b.horn_yaw+m['yaw']*YS*st['yaw']*(1-min(b.horn_yaw_damping,P['HORN_DAMPING_CAP']))*DT)); b.horn_yaw_velocity=(q-b.horn_yaw)/DT; b.horn_yaw=q
    if old and touch and abs(b.horn_yaw_velocity)>.1:  # the old rule's fixed shove (approximate: on the one it touches)
        c,z=math.cos(b.rotation),math.sin(b.rotation); q=P['YAW_GRIND_PUSH']*DT; o.vx+=c*q; o.vz+=z*q; o.pending_lift+=P['YAW_GRIND_LIFT']*DT; g=P['YAW_GRIND_TILT']/DT*.71; o.pitch_velocity-=c*g; o.roll_velocity+=z*g
def fight(ta,tv,seed,new):
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    rng=random.Random(seed); B=[mk(ta,-30,0,rng.uniform(-1,1),5),mk(tv,30,0,PI+rng.uniform(-1,1),6)]; M=[dict(next=0,hold=0.) for _ in B]; ns['beetles']=B; ns['active_player_count']=2
    P['HIT_SYSTEM']=new; ns.setdefault('network_manager',None); touch=False; run=[0,0]; r=dict(feet=0.,weak=0,longest=0,touch=0,stick=0,spd=0.,ov=0,big=0,tilt=0.,flat=0); st_=0
    for s in range(int(SEC/DT)):
        ns['physics_frame']+=1
        for b in B: b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.horn_burial=getattr(b,'horn_burial',0.)*.85
        for i in(0,1): drive(B[i],B[1-i],M[i],rng,s,touch,not new)
        for b in B: b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        near=math.hypot(B[0].x-B[1].x,B[0].z-B[1].z)<60; pk,sf,ov=con(*B) if near else (None,None,0); touch=pk is not None; v0=[(b.vx,b.vy,b.vz) for b in B]
        if new: ns['beetle_hit'](*B,P,pk,sf)
        else: bc(*B,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        r['touch']+=touch; st_=st_+1 if touch else 0; r['stick']=max(r['stick'],st_); r['ov']=max(r['ov'],ov); r['big']+=any(math.dist(v0[i],(b.vx,b.vy,b.vz))>6 for i,b in enumerate(B))
        for i,b in enumerate(B):
            assert math.isfinite(b.x+b.y+b.z+b.vx+b.vy+b.vz),'broke'
            k=math.degrees(math.hypot(b.pitch,b.roll)); off=b.airborne_h or k>18; run[i]=run[i]+1 if off else 0; r['weak']+=off; r['longest']=max(r['longest'],run[i]); r['feet']=max(r['feet'],b.air_gap-.5); r['spd']=max(r['spd'],math.hypot(b.vx,b.vz)); r['tilt']=max(r['tilt'],k); r['flat']=max(r['flat'],abs(b.vy))
    return r
if __name__=='__main__':
    print(f'{N} fights of {SEC:.0f} s per pair, 9 pairs of rhino / stag / hercules')
    for nm,new,th in(('old game',0,1.),('new',1,1.),('new, Throw Height 3',1,3.)):
        P['NEW_THROW_HEIGHT']=th; t0=T0.time(); R=[fight(a,b,100*i+10*j+n,new) for i,a in enumerate(TID) for j,b in enumerate(TID) for n in range(N)]
        g=lambda k:np.array([r[k] for r in R],float); L=g('longest')*DT; S=g('stick')*DT
        print(f"{nm:20} | feet off floor: usual best {np.median(g('feet')):.1f}, most {g('feet').max():.1f} | weak/no walking {100*g('weak').sum()*DT/(2*SEC*len(R)):.0f}% of the time, longest in a row usual {np.median(L):.1f} s, worst {L.max():.1f} s, over 1.5 s in {(L>1.5).sum()}/{len(R)} | touching {100*g('touch').sum()*DT/(SEC*len(R)):.0f}%, longest usual {np.median(S):.1f} worst {S.max():.1f} s | hits over 6 u/s per fight {g('big').mean():.1f} | top speed {g('spd').max():.0f} | tilt usual {np.median(g('tilt')):.0f} most {g('tilt').max():.0f} | overlap usual {np.median(g('ov')):.0f} most {g('ov').max():.0f} ({T0.time()-t0:.0f}s)",flush=True)

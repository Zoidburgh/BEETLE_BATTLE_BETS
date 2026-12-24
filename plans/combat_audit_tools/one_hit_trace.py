import sys,warnings; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
hd=open(sys.argv[2]+'/hd4.py').read(); a0=hd.index('def contact('); a1=hd.index('for k in(KK,)'); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[a0:a1])
Ls=src.split('\n')
for pw in(1.,2.):
    P['HIT_POWER']=pw
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame','horn_cross_prev_segs'): 
        if k in ns: ns[k].clear()
    ns['physics_frame']+=100; v=mk('rhino',0,0,PI/2,6); a=mk('rhino',-30.,3.,0.,5); a.vx=14.; a.forward_bonus=.6; ns['beetles']=[a,v]; ns['active_player_count']=2; T0=None; row=[]
    for s in range(60):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=18.4
        if not a.airborne_h: a.apply_force(120*1.6*math.cos(a.rotation),120*1.6*math.sin(a.rotation),DT)
        LOG.clear(); TB.on=True
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        up=[(l,round(d,1)) for c,q,l,d in LOG if c==6 and q=='vx' and abs(d)>.3]; LOG.clear(); TB.on=False
        for b in(a,v): floorstep(b)
        pk=contact(a,v)[0]; TB.on=True; bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk); TB.on=False
        hit=[(l,round(d,1)) for c,q,l,d in LOG if c==6 and q=='vx' and abs(d)>.3]
        if pk and T0 is None: T0=s
        if T0 is not None and s<T0+16: row.append(f"  +{s-T0:2d} {'HIT' if pk else '   '} victim x {v.x:5.1f} vx {v.vx:5.1f} vz {v.vz:5.1f} y {v.y:4.1f} | attacker vx {a.vx:5.1f} | friction/caps {up} | hit {hit}")
    print('HIT_POWER',pw); print('\n'.join(row))

# BACK LANDING: a beetle falls onto a standing one, old and new hit system. Run from repo root: python plans/combat_audit_tools/back_land_check.py [new|old|both] [walk = the lower one walks] [legs = the upper one walks]
import sys; ARGS=sys.argv[1:]; WH=(sys.argv[1:] or ['both'])[0]; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None); ns.setdefault('drop_anchor',[None]*4); GRIP=[float(w) for w in ARGS if w[0].isdigit()]; WALK='walk' in ARGS; P['HIT_GRIP']=GRIP[0] if GRIP else P['HIT_GRIP']
def land(tt,tb,ox,oz,face,h,new,secs=2.):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    P['HIT_SYSTEM']=new; a=mk(tt,ox,oz,face,5); b=mk(tb,0,0,0.,6); a.y+=h; a.on_ground=False; a.airborne_h=True; a.air_gap=99.; ns['beetles']=[a,b]; ns['active_player_count']=2
    r=dict(hit=None,off=None,bounce=0.,atilt=0.,btilt=0.,bdrop=0.,spd=0.,clip=0,n=0,bup=0.,side=0.)
    for s in range(int(secs/DT)):
        ns['physics_frame']+=1
        for q in(a,b): q.save_previous_state(); q.moment_of_inertia=q.pitch_inertia=q.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[q.horn_type_id]['weight']; q.turn_input_rate=0.; q.rotation+=q.angular_velocity*DT; q.update_physics(DT); floorstep(q); q.in_horn_collision=False
        if WALK and not b.airborne_h: b.apply_force(120*ST[b.horn_type_id]['accel']/ST[b.horn_type_id]['weight'],0.,DT)
        if 'legs' in ARGS and ns['_on_a_back'](a): a.apply_force(120*ST[a.horn_type_id]['accel']/ST[a.horn_type_id]['weight']*math.cos(a.rotation),120*ST[a.horn_type_id]['accel']/ST[a.horn_type_id]['weight']*math.sin(a.rotation),DT)
        pk,sf,o=con(a,b)
        if pk: r['n']+=1; r['clip']+=o>5; r['hit']=s if r['hit'] is None else r['hit']
        if new: ns['beetle_hit'](a,b,P,pk,sf)
        else: bc(a,b,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        if r['hit'] is not None:
            r['bounce']=max(r['bounce'],a.vy); r['atilt']=max(r['atilt'],math.degrees(math.hypot(a.pitch,a.roll))); r['btilt']=max(r['btilt'],math.degrees(math.hypot(b.pitch,b.roll))); r['spd']=max(r['spd'],math.hypot(a.vx,a.vz)); r['bup']=max(r['bup'],b.air_gap-.5)
            if r['off'] is None and a.on_ground and a.air_gap<=1.: r['off']=s
    r['end']=a.air_gap-.5; r['side']=math.hypot(a.x-ox,a.z-oz); return r
if __name__=='__main__':
    for new in {'new':(1,),'old':(0,),'both':(0,1)}[WH]:
        for h in((14.,) if WALK or 'legs' in ARGS else (6.,14.)):
            q=[land(t,u,x,z,f,h,new) for t,u in(('rhino','rhino'),('stag','hercules'),('hercules','rhino')) for x,z in((0,0),(-4,0),(0,4)) for f in(1.6 if x else .4,)]; q=[r for r in q if r['hit'] is not None]; g=lambda k:np.array([x[k] for x in q],float)
            t=np.array([(r['off']-r['hit'])*DT if r['off'] is not None else 9. for r in q])
            print(f"{'NEW' if new else 'OLD'} drop {h:.0f}: {len(q)} landed on it | gets off after usual {np.median(t):.2f} s, worst {t[t<9].max() if (t<9).any() else 9:.2f}, never in 2 s {(t>8).sum()} | still up there at the end: feet {np.round(g('end')[g('end')>1],1)} | bounce up {np.median(g('bounce')):.0f} most {g('bounce').max():.0f} u/s | slides at {np.median(g('spd')):.0f} most {g('spd').max():.0f}, ends {np.median(g('side')):.0f} away | tilt top {np.median(g('atilt')):.0f}/{g('atilt').max():.0f} bottom {np.median(g('btilt')):.0f}/{g('btilt').max():.0f} | bottom thrown {g('bup').max():.1f} | deep clip steps {100*g('clip').sum()/g('n').sum():.0f}%",flush=True)

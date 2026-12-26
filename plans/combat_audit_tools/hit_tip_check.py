# S3 CHECK: hits tip the victim away when they land above its middle, same at every heading, and how long that costs control.
# Run from repo root: python plans/combat_audit_tools/hit_tip_check.py
import sys; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
P['NEW_FOOTING']=0.; P['NEW_HIT_STRENGTH']=1.; ns['_move_apart']=ns['_way_out']=ns['_touch_direction']=lambda *a,**k:None; hit=ns['beetle_hit']; bad=0; leg=[0]*8+[1]
print('ONE HIT, rhino at walking speed 12.5 into the middle of a standing rhino. lean = speed of its top along the push, rad/s')
for h in(9,6,4,2,1):
    row=[]
    for part,face in(('front/back',0.),('side',PI/2)):
        q=[]
        for hd in np.linspace(0,2*PI,9)[:-1]:   # turn the whole scene
            c,s=math.cos(hd),math.sin(hd); v=mk('rhino',0,0,hd+face,6); a=mk('rhino',-19*c,-19*s,hd,5); a.vx,a.vz=12.5*c,12.5*s; sf=[-4*c,v.y+h,-4*s,5,-c,0.,-s,0.]
            hit(a,v,P,leg,sf); q.append((-(v.pitch_velocity*c)+v.roll_velocity*s,-(v.pitch_velocity*-s)+v.roll_velocity*c,math.hypot(v.vx,v.vz)))
            u,z=ns['_surface_speed'](a,*sf[:3]),ns['_surface_speed'](v,*sf[:3]); left=(u[0]-z[0])*c+(u[2]-z[2])*s; bad+=abs(left)>.35
        q=np.array(q); bad+=np.ptp(q,0).max()>1e-6 or abs(q[:,1]).max()>1e-6; m=ns['_body_spread'](mk('rhino',0,0,0,6))[1]; bad+=(q[0,0]>0)!=(h>m); row.append(f"{part}: speed {q[0,2]:4.1f} lean {q[0,0]:+5.2f}")
    print(f"touch height {h}:",' | '.join(row))
print('FAILED checks:',bad)
print('BIGGEST HITS, played out: full charge head-on into a standing rhino, old | new (tilt, time without full control = airborne or > 18 deg)')
def charge(t,face,new,off):
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    st=ST[TID[t]]; a=mk(t,-32,off,0.,5); v=mk('rhino',0,0,face,6); a.horn_pitch={'rhino':ns['HORN_DEFAULT_PITCH'],'stag':ns['HORN_DEFAULT_PITCH_STAG'],'hercules':ns['HORN_DEFAULT_PITCH_HERCULES']}[t]; v.horn_pitch=ns['HORN_DEFAULT_PITCH']
    a.forward_bonus=st['charge']; a.vx=P['FORWARD_SPEED']*st['fwd']*(1+st['charge']); a.turn_input_rate=v.turn_input_rate=0.; ns['beetles']=[a,v]; ns['active_player_count']=2; first=None; tl=[0,0]; lost=[0,0]; x0=None; ov=0
    for s in range(150):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']
        if first is None or s-first<20: a.apply_force(120*(1+a.forward_bonus)*st['accel']/st['weight'],0,DT)   # keeps driving a third of a second
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        pk,sf,o=con(a,v); ov=max(ov,o)
        if pk and first is None: first=s; x0=v.x
        ns['beetle_hit'](a,v,P,pk,sf) if new else bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk,surface=sf)
        for i,b in enumerate((a,v)):
            k=math.degrees(math.hypot(b.pitch,b.roll)); tl[i]=max(tl[i],k)
            if first is not None and (b.airborne_h or k>18): lost[i]+=1
    return (abs(v.x-x0),tl[1],lost[1]*DT,tl[0],lost[0]*DT,ov) if first is not None else None
for t in TID:
    for face,nm in((PI,'face to face'),(PI/2,'into its side'),(0.,'from behind')):
        for new in(0,1):
            q=[r for r in(charge(t,face,new,o) for o in(-3,0,3)) if r]; m=np.mean(q,0); print(f"{t:9}{nm:14}{'NEW' if new else 'old'} thrown {m[0]:5.1f} | victim tilt {m[1]:4.0f} deg, no control {m[2]:.2f} s (worst {max(r[2] for r in q):.2f}) | attacker tilt {m[3]:4.0f}, no control {m[4]:.2f} s | overlap {m[5]:.0f}",flush=True)

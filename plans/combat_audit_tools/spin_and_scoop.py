import sys,warnings; warnings.filterwarnings('ignore'); sys.argv=[sys.argv[0],sys.argv[1]]
exec(open(sys.argv[1]+'/sim.py').read())
for t in TID:
    B0,Lg=GEO[t]; X=np.unique(np.vstack([B0,Lg]),axis=0); w=ST[TID[t]]['weight']
    kk=(X[:,0]**2+X[:,2]**2).mean()
    print(t,'yaw inertia per unit mass from its voxels (about pivot) %.0f'%kk,'| game uses 18.4, and 18.4/1.95=%.1f for hit torque'%(18.4/1.95))
print('\nspin a hit gives vs lever arm (closing 10 u/s, equal weight):')
for r in(2,4,6,8,10):
    J=.7*1.025*10; w=J*r*1.95/18.4; K=40
    Jp=1.025*10/(2+r*r/K)   # rigid body, victim free to spin
    print(f' off-center {r:2d}: game spin {min(w,8):.1f} rad/s (raw {w:.1f}), struck point flies at {min(w,8)*r+J:.0f} u/s; rigid body {Jp*r/K:.1f} rad/s, {Jp*r*r/K+Jp:.0f} u/s')
print('\nsame head-on scoop, horn lifts from touch; victim only faces another way (full physics):')
nh=lambda b,l:( (lambda th:( (lambda x,z:(x*math.sin(b.pitch))*math.cos(b.roll)-z*math.sin(b.roll))(l[0]*math.cos(th)-l[1]*math.sin(th),l[0]*math.sin(th)+l[1]*math.cos(th))))(b.rotation))
for deg in range(0,360,45):
    th=math.radians(deg)
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'): ns[k].clear()
    v=mk('rhino',.25,.25,th,6); a=mk('rhino',.25+30*math.cos(th),.25+30*math.sin(th),th+PI,5); a.horn_pitch=-.08; T=None; best=[0,0]; tq=0; out=None;hits=0
    for s in range(110):
        ns['physics_frame']+=1
        for b in(a,v): b.save_previous_state()
        if not a.airborne_h: a.apply_force(150*math.cos(a.rotation),150*math.sin(a.rotation),DT)
        a.horn_pitch_velocity=0.
        if T is not None and a.horn_pitch<.85: a.horn_pitch+=2*DT; a.horn_pitch_velocity=2.
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        for b in(a,v): floorstep(b)
        pk,_,_,_=contact(a,v); hits+=pk is not None
        if pk and T is None: T=s
        bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk)
        tq=max(tq,math.hypot(v.pitch_velocity,v.roll_velocity))
        if T is not None and s==T+18: out=(math.degrees(math.asin(max(-1,min(1,nh(v,(1,0)))))),math.degrees(math.asin(max(-1,min(1,nh(v,(0,1)))))))
    print(f'  faces {deg:3d}: 0.3s after touch nose {out[0]:+4.0f} deg, right side {out[1]:+4.0f} deg | peak tilt speed {math.degrees(tq):.0f} deg/s, contact steps {hits}' if out else (deg,'no touch'))

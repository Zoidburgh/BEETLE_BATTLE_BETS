import sys,warnings,collections; warnings.filterwarnings('ignore'); _=open(sys.argv[1]+'/sim.py').read(); exec(_)
hd=open(sys.argv[2]+'/hd3.py').read(); a0=hd.index('def contact('); a1=hd.index('for k in(KK,)'); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[a0:a1])
L=src.split('\n')
# two rhinos resting horn to horn, nobody drives; beetle A only pitches its horn up/down
for k,sp in((0.,4.),(0.,2.),(.53,2.),(1.,2.)):
    P['HIT_DIRECTION']=k; P['HIT_SPIN']=sp; rng=np.random.default_rng(3); out=[]; SRC=collections.Counter()
    for i in range(24):
        for q in('horn_cross_sign_prev','horn_cross_fire_frame','horn_cross_prev_segs','_pair_tip_blend'):
            if q in ns: ns[q].clear()
        ns['physics_frame']+=100; ang=rng.uniform(-.9,.9); off=rng.uniform(-5,5)
        v=mk('rhino',0,0,0.,6); v.horn_pitch=rng.uniform(0,.5); a=mk('rhino',0,0,PI+ang,5); a.horn_pitch=0.
        for d in np.arange(46,14,-.5):
            a.x=d; a.z=off+d*math.sin(ang)*.0
            if contact(a,v)[0] is not None: a.x=d+.6; break
        ns['beetles']=[a,v]; ns['active_player_count']=2; x0=(a.x,a.z,v.x,v.z); mxa=0; steps=0; dirn=1; big=0
        for s in range(60):
            ns['physics_frame']+=1
            for b in(a,v):
                b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16
            np_=max(-.08,min(.8,a.horn_pitch+dirn*2*DT)); a.horn_pitch_velocity=dirn*2. if abs(np_-a.horn_pitch)>1e-6 else 0.; a.horn_pitch=np_
            if s==30: dirn=-1
            LOG.clear(); TB.on=True; p=(a.x,a.z)
            for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
            TB.on=False
            for b in(a,v): floorstep(b)
            pk=contact(a,v)[0]; TB.on=True; bc(a,v,P,precomputed_collision=1 if pk else 0,precomputed_pack=pk); TB.on=False
            steps+=pk is not None; big=max(big,math.hypot(a.x-p[0],a.z-p[1]))
            acc=collections.defaultdict(float)
            for c,q,l,dl in LOG:
                if c==5 and l>22000 and q in('x','z','vx','vz'): acc[l]+=abs(dl)*(DT/.1 if q[0]=='v' else 1)
            for l,dl in acc.items(): SRC[l]+=dl
        if steps: out.append((math.hypot(a.x-x0[0],a.z-x0[1]),math.hypot(v.x-x0[2],v.z-x0[3]),big,abs(math.degrees(a.rotation-PI-ang)),steps))
    o=np.array(out); print(f"dir {k} spin {sp:.0f}: cases {len(o)} | pitching beetle moved p50/90/max {np.percentile(o[:,0],[50,90,100]).round(1)} other moved {np.percentile(o[:,1],[50,90,100]).round(1)} | biggest one-step {o[:,2].max():.2f} | pitcher turned p50/90 {np.percentile(o[:,3],[50,90]).round(0)} | contact steps {o[:,4].mean():.0f}")
    if k in(0.,.53) and sp==2.:
        for l,t in SRC.most_common(6): print('     ',round(t,2),l,L[l-1].strip()[:90])

import sys,warnings,os,time; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# same fights, slider 0 vs 1: ghost pushes, and does clipping get worse?
cs=ns['collision_stats']; oc=contact; t0=time.time()
def contact(a,v):
    r=oc(a,v); A=r[1]; V=r[2]
    B=GEO[v.horn_type][0]; 
    # real voxels sharing a cell = true overlap depth
    sv={tuple(p) for p in V}; OV.append(sum(tuple(p) in sv for p in A)); return r
for k in(0,1):
    P['PUSH_ONLY_ON_TOUCH']=k; rng=np.random.default_rng(int(os.environ.get('SEED',5))); f0=dict(cs); nc=cn=gv=gp=0; ov=[]; st=0; spin=[]
    n=0
    for m in('ram','lift','both'):
        for ta in TID:
            for tv in TID:
                for i in range(3):
                    ns['physics_frame']+=100; OV=[]; rows,a,v=fight(rng,ta,tv,m,60); n+=1
                    for r,o in zip(rows,OV):
                        st+=1
                        if r['c']: cn+=1; ov.append(o); continue
                        nc+=1; s={q:0. for q in('x','z','vx','vz')}
                        for c,q,ln,d in r['log']:
                            if ln>22000 and q in s and c==6: s[q]+=d
                        gp+=math.hypot(s['x'],s['z'])>.01; gv+=math.hypot(s['vx'],s['vz'])>.05
    d={q:cs[q]-f0.get(q,0) for q in cs if isinstance(cs[q],(int,float)) and q in('deep_clip_events','horn_crossing_fires','shaft_pushes','leg_cage_contacts','body_sep_pushes','shaft_penetration_fixes')}
    ov=np.array(ov); print(f'slider {k}: fights {n} steps {st} contact {cn} | no-contact steps that moved the victim: position {gp} velocity {gv} | shared cells p50/90/99/max {np.percentile(ov,[50,90,99,100]).round(1)} steps>=20: {(ov>=20).sum()} |',d, round(time.time()-t0),'s')

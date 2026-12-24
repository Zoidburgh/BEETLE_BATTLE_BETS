import sys,warnings,time as TT; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# same fights at several Hit Spin settings: one-step spin jumps, how far victims turn, knockback, clipping
cs=ns['collision_stats']; t0=TT.time(); ks=[float(q) for q in sys.argv[2].split(',')]
for k in ks:
    P['HIT_SPIN']=k; rng=np.random.default_rng(5); J=[];TURN=[];KB=[];n=0;pk=[];cn=0;c0=(cs['deep_clip_events'],cs.get('body_clip_steps',0)); AJ=[]
    for m in('ram','lift','both'):
        for ta in TID:
            for i in range(4):
                ns['physics_frame']+=100; rows,a,v=fight(rng,ta,'rhino',m,55); n+=1
                if not any(r['c'] for r in rows): continue
                f=next(i for i,r in enumerate(rows) if r['c']); cn+=sum(r['c'] for r in rows)
                w=[0.]+[r['w'] for r in rows]; d=np.abs(np.diff(w)); J+=list(d); pk.append(max(map(abs,w)))
                e=rows[min(len(rows)-1,f+20)]; s=rows[max(0,f-1)]
                TURN.append(abs(math.degrees(e['rot']-s['rot']))); KB.append(math.hypot(e['v'][0]-s['v'][0],e['v'][2]-s['v'][2]))
                for r in rows: AJ.append(sum(d_ for c,q,l,d_ in r['log'] if c==5 and q=='angular_velocity' and l>22000))
    J=np.array(J); AJ=np.abs(AJ)
    print(f"HIT_SPIN {k:4.0f}: fights {len(TURN)} contact {cn} | victim one-step spin jumps >2: {(J>2).sum()} >4: {(J>4).sum()} max {J.max():.1f} rad/s | peak spin p50/90 {np.percentile(pk,[50,90]).round(1)} | turned 1/3 s after hit, deg p50/90 {np.percentile(TURN,[50,90]).round(0)} | knockback {np.median(KB):.1f} | attacker jumps >2 {(AJ>2).sum()} | clips old/new counter {cs['deep_clip_events']-c0[0]}/{cs.get('body_clip_steps',0)-c0[1]} | {TT.time()-t0:.0f}s",flush=True)

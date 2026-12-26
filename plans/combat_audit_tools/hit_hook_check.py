# LIFTING from every side with a rising horn, new rule, Lift Hook on / off. Per case: feet off floor / center up / tilt / seconds of weak walking.
# Run from repo root: python plans/combat_audit_tools/hit_hook_check.py
src=open('plans/combat_audit_tools/hit_scoop_air.py').read(); exec(src[:src.index('for t in WHO_:')])
ns.setdefault('network_manager',None); HIT_SYSTEM=1; P['HIT_SYSTEM']=1; WAIT=4
for t in TID:
    for hk in(0.,1.):
        P['NEW_HOOK']=hk; o=[]
        for f,nm in((0.,'butt'),(.35,'butt angled'),(PI/2,'side'),(PI,'front')):
            hi[0]=0.; UP=[];DN=[]; r=go(t,'horn','WU',f,17,1,steps=80)
            if r: o.append(f"{nm} {hi[0]:.0f} / {r['up']:.1f} / {r['tilt']:.0f} / {r['ctl']:.1f}")
        print(f"{t:9}hook {'on ' if hk else 'off'}| "+' | '.join(o),flush=True)

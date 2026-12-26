# S4: scoops, REAL height: how far the lowest foot leaves the floor (the center also rises when the beetle only tips), old and new.
# Run from repo root: python plans/combat_audit_tools/hit_scoop_air.py [types]
import sys; WHO_=sys.argv[1:] or ["rhino","stag","hercules"]; sys.argv=["x","rhino"]
src_=open('plans/combat_audit_tools/hit_scoop_low.py').read().split("exec(S)")[0]; exec(src_); exec(S)
ofl=floorstep; hi=[0.]
def floorstep(b):
    r=ofl(b)
    if len(ns['beetles'])>1 and b is ns['beetles'][1]: hi[0]=max(hi[0],vox(b)[:,1].min()-1.)
    return r
for t in WHO_:
    for WAIT in(0,8,16):
        for HIT_SYSTEM in(0,1):
            o=[]
            for i,f in enumerate((0.,PI/2,PI,-PI/2)):
                for k,d in enumerate((15,17,19)):
                    hi[0]=0.; UP=[];DN=[]; r=go(t,'horn','WU',f,d,1 if (i+k)%2 else -1,steps=80)
                    if r: o.append((round(float(hi[0])),round(float(r['up']),1),round(r['tilt']),round(r['ctl'],1)))
            print(f"{t:9}wait {WAIT:2} {'NEW' if HIT_SYSTEM else 'old'} (feet off floor, center up, tilt, no control s): {o}",flush=True)

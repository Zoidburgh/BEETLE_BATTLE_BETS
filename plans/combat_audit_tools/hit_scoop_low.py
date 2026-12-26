# S4: REAL scoops: horn all the way down, walk in under them, then raise it WAIT steps after the first touch. Old against new.
# Run from repo root: python plans/combat_audit_tools/hit_scoop_low.py [types]
import sys; W=sys.argv[1:] or ['rhino','stag','hercules']; sys.argv=['x','both']+W
S=open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0]
for a,b in(("a.horn_pitch=REST[ta]; st=ST[TID[ta]]","st=ST[TID[ta]]; a.horn_pitch=math.radians(st['pitch_dn'])"),("s-first<25:\n            sp=2.","WAIT<=s-first<WAIT+25:\n            sp=2."),("if s-first>=25: break","if s-first>=WAIT+25: break"),("if last and sf and s-first<15:","UP.append(ns['_surface_speed'](a,*sf[:3])[1] if last and sf else 0.); DN.append(-sf[5]/max(1e-6,math.dist((0,0,0),sf[4:7])) if last and sf else 0.)\n        if last and sf and s-first<15:")):
    assert S.count(a)==1,a; S=S.replace(a,b)
exec(S)
for t in W:
    for WAIT in(0,8,16):
        for HIT_SYSTEM in(0,1):
            q=[]; UD=[]
            for i,f in enumerate((0.,PI/2,PI,-PI/2)):
                for k,d in enumerate((15,17,19)):
                    UP=[];DN=[]; r=go(t,'horn','WU',f,d,1 if (i+k)%2 else -1,steps=80)
                    if r: q.append(r); m=[x for u,x in zip(UP,DN) if u>3]; UD.append(np.mean(m) if m else np.nan)
            print(f"{t:9}raise {WAIT:2} steps after touch {'NEW' if HIT_SYSTEM else 'old'} | up avg {np.mean([r['up'] for r in q]):5.2f} each {[round(float(r['up']),1) for r in q]} | horn under them while rising (1 = straight under): {[round(float(x),1) for x in UD]} | tilt {np.mean([r['tilt'] for r in q]):3.0f} worst no control {max(r['ctl'] for r in q):.2f}",flush=True)

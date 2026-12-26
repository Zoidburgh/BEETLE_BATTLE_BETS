# S4: scoops only (quick), old against new, every case. Run from repo root: ... hit_scoop.py [types]
import sys; W=sys.argv[1:] or ['rhino','stag','hercules']; sys.argv=['x','both']+W
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
for t in W:
    for act,nm in(('WU','walk + scoop'),('TU','turn + scoop')):
        for HIT_SYSTEM in(0,1):
            q=[]
            for i,f in enumerate((0.,PI/2,PI,-PI/2)):
                for k,d in enumerate((15,19,23)):
                    r=go(t,'horn',act,f,d,1 if (i+k)%2 else -1)
                    if r: q.append(r)
            print(f"{t:9}{nm:13}{'NEW' if HIT_SYSTEM else 'old'} up avg {np.mean([r['up'] for r in q]):5.2f} each {[round(float(r['up']),1) for r in q]} | tilt {np.mean([r['tilt'] for r in q]):4.0f} | worst no control {max(r['ctl'] for r in q):.2f}",flush=True)

# Which old rule moves the VICTIM, per move. Line ranges = beetle_physics.py at 14ab7f0: update them if the file moved.
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
import collections as C
N0=src[:src.index('def beetle_collision(')].count('\n')+1
def rule(l,k):
    for a,b,n in ((23700,23803,'tips about to meet'),(23804,23875,'body near a horn'),(23876,24010,'horns crossing'),(24092,24135,'body overlap'),(24136,24200,'legs vs horn'),(24560,25200,'side of horn'),(25201,25410,'horn against horn'),(25640,25760,'lift'),(25761,25870,'spin from leverage/away'),(25871,25935,'horn tip tilt'),(25936,26000,'overlap push-out (horn)'),(26001,26050,'overlap push-out (body)'),(26090,26135,'body tilt'),(26570,26660,'main hit'),(26661,26750,'hit pop/tilt'),(26780,26810,'main hit spin')):
        if a<=l<=b: return n
    return 'other'
obc=bc; D=None
def bc(a,v,p,**k):
    LOG.clear(); TB.on=True; r=obc(a,v,p,**k); TB.on=False
    for c,kk,l,d in LOG:
        if c!=6: continue
        if l<N0:   # helper: _add_lift_tilt/_horn_push/_hit_*
            n='horn push (from turn)' if 23590<=l<=23607 else 'helper tilt/pop'
        else: n=rule(l,kk)
        if kk in('x','z'): D[n]['pos']+=abs(d)
        elif kk in('vx','vz'): D[n]['vel']+=abs(d)
        elif kk in('vy','pending_lift'): D[n]['up']+=abs(d)
        elif kk in('angular_velocity','pending_yaw'): D[n]['spin']+=abs(d)
        elif kk in('pending_pitch','pending_roll','pitch_velocity','roll_velocity'): D[n]['tilt']+=abs(d)
    return r
for ta in TID:
  for part,act,nm in JOB:
    if act=='U': continue
    D=C.defaultdict(lambda:C.Counter()); q=0
    for i,f in enumerate((0.,PI/2,PI,-PI/2)):
        for k,d in enumerate({'horn':(15,19,23),'side':(12,14,16),'butt':(14,17,20)}[part]):
            q+=go(ta,part,act,f,d,1 if (i+k)%2 else -1) is not None
    # velocity becomes about v*DT/(1-.88) voxels of travel on the ground
    T=C.Counter({n:c['pos']+c['vel']*DT/.12 for n,c in D.items()}); s=sum(T.values()) or 1
    print(ta,nm,'| sideways travel share:',', '.join(f"{n} {v/s*100:.0f}%" for n,v in T.most_common(5) if v/s>.03),'| up:',', '.join(f"{n} {c['up']/q:.1f}" for n,c in D.items() if c['up']/q>.2),flush=True)
# hercules walk+scoop: does it lift at all, when does the horn touch, pitch range
print('herc pitch', ST[2]['pitch_up'],ST[2]['pitch_dn'])

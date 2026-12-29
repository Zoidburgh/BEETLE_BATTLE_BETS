# BALL BOWL: every type driving / turning / standing all over the bowl. Shakes of the body (nose, side lean, height: a move undone again right after) and feet that
# click there and back. Run from repo root with PYTHONPATH=plans/combat_audit_tools. args: [types] ; BP_SRC=<source> to compare
import sys; _W=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/ball_rest_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
WAYS={'stand':(0,0),'drive':(1,0),'drive+turn':(1,1),'turn':(0,1),'back+turn':(-1,1)}
def run(t,way,seed,secs=4.):
    rng=np.random.default_rng(seed); fw,tn=WAYS[way]; w=rng.uniform(-3.1,3.1); r=rng.uniform(5,50); tn*=rng.choice([-1,1])
    b=ns['Beetle'](r*math.cos(w),r*math.sin(w),rng.uniform(-3.1,3.1),5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; b.is_falling=False; b.turn_input_rate=0.; b.airborne_h=False; b.air_gap=0.; b.slope_gx=b.slope_gz=0.
    b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; ns['beetles']=[b]; ns['active_player_count']=1; R=[]; acc=ST[b.horn_type_id]['accel']/ST[b.horn_type_id]['weight']
    for s in range(int(secs*60)):
        ns['physics_frame']+=1; b.save_previous_state(); b._own_v0=(b.vx,b.vz); b.forward_bonus=0.
        if fw: f=fw*ns['MOVE_FORCE']*acc*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        b.turn_input_rate=2.5*tn; b.rotation+=2.5*tn*DT; b.update_physics(DT); ns['apply_bowl_slide'](b,P); feetstep(b,t)
        R.append((math.degrees(b.pitch),math.degrees(b.roll),b.y,b.air_gap,math.hypot(b.x,b.z),*(getattr(b,'_leg_bend',None) or [0]*8)))
    return np.array(R,float)[30:]
def undone(v,least):
    d=np.diff(v); return (d[1:]*d[:-1]<0)&(np.minimum(abs(d[1:]),abs(d[:-1]))>least)
def clicks(v):
    k=np.where(np.diff(v))[0]; return sum(b-a<=12 and v[a]==v[b+1] for a,b in zip(k,k[1:]))
if __name__=='__main__':
    for t in _W or list(ns['HORN_TYPE_IDS']):
        for way in WAYS:
            E=[run(t,way,q) for q in range(10)]; sec=sum(len(e) for e in E)/60.
            n=[sum(undone(e[:,i],l).sum() for e in E)/sec for i,l in((0,.3),(1,.3),(2,.05))]; big=[max(abs(np.diff(e[:,i])).max() for e in E) for i in(0,1,2)]
            print('%-10s %-10s shakes per s: nose %.2f side %.2f height %.2f | biggest step %.1f / %.1f deg, %.2f high | feet there and back %.2f/s, clicks %.1f/s | off the ground %.0f%%'%(t,way,*n,*big,sum(clicks(e[:,5+k]) for e in E for k in range(8))/sec,sum((np.diff(e[:,5:],axis=0)!=0).sum() for e in E)/sec,100*np.mean([ (e[:,3]>.8).mean() for e in E])),flush=True)

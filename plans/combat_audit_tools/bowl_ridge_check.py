# BALL BOWL: can a beetle run along the ridge behind a goal, from one back corner to the other? Charging / walking / stopping halfway.
# Real drive, slope block, weight rule. args: key=value overrides of ARENAS['ballbowl']
import sys
KV=[q.split('=') for q in sys.argv[1:] if '=' in q]; TYPES=[q for q in sys.argv[1:] if '=' not in q]; sys.argv=['x']
_s=open('plans/combat_audit_tools/bowl_pulse_check.py').read().split("if __name__")[0]
_a,_b=_s.split("_S=ns['simulation']")
exec(_a.split("\nexec(")[0]); _p="for q,v in KV: sn['ARENAS']['ballbowl'][q]=float(v)\n"
_r=open('plans/combat_audit_tools/run_up_wall.py').read().split("\nty={")[0].replace("('rhino','hercules','stag')","('rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe')")
sys.argv=['x','1','ballbowl']; _r=_r.replace("P['SLOPE_SPEED']=KK;",_p+"P['SLOPE_SPEED']=KK;",1); exec(_r); exec("_S=ns['simulation']"+_b)
def run(t,charge,stop=None,want=54.,trace=False,side=1):
    st=ns['BEETLE_TYPE_STATS'][ns['HORN_TYPE_IDS'][t]]; w=-.80; r0=50.; b=ns['Beetle'](r0*math.cos(w),r0*math.sin(w),w+1.5708,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True
    acc=st['accel']/st['weight']; ch=st['charge'] if charge else 0.; lost=0; T=[]; low=99.
    for s in range(420):
        b._own_v0=(b.vx,b.vz); b.forward_bonus=ch; w=math.atan2(b.z,b.x); r=math.hypot(b.x,b.z); go_=stop is None or w<stop
        d=(w+1.5708-max(-.9,min(.9,(want-r)*.25)))-b.rotation; d=(d+math.pi)%(2*math.pi)-math.pi; m=ns['ROTATION_SPEED']*st['turn']*(1-st['turn_nerf']*(1 if charge else 0))*DT
        if go_:
            b.rotation+=max(-m,min(m,d)); f=ns['MOVE_FORCE']*acc*(1+ch)*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        else: b.forward_bonus=0.
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns['apply_bowl_slide'](b,P); seen(b)
        ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        c=ns['_cog_floor_height'](*ns['_weight_over_feet'](b,b.x,b.z)); lost=lost+1 if c<-100 or fy<-100 else 0
        T.append((math.degrees(w),r,b.y,math.hypot(b.vx,b.vz),lost))
        if lost>8 or ns['_down_a_goal'](b): return 'FELL',math.degrees(w),s/60,T
        if w>.72: return 'across',math.degrees(w),s/60,T
        sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); lw=min(body,horn) if hit>CAP else body
        b._y_above_low=b.y-(fy+lw); b.air_gap=max(0.,lw-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        if lw<.5 and not lost: b.y+=min(.5-lw,1.2); b.vy=max(b.vy,gr(b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
    return 'stays',math.degrees(w),s/60,T
if __name__=='__main__':
    H=np.array(ns['floor_height_ext_np'],float); print('ridge heights at z 0:',[(r,round(float(ns['_bowl_ground'](r,0.)[0]),1)) for r in(44,48,51,53,55,56.5,57.5)],'steepest',round(max(np.abs(np.diff(H[8:120],axis=0)).max(),np.abs(np.diff(H[:,8:120],axis=1)).max()),2))
    for t in TYPES or ns['HORN_TYPE_IDS']:
        o=[]
        for c,s in((1,None),(0,None),(1,0.),(0,0.)):
            q=max((run(t,c,s,w) for w in(52.,54.,56.)),key=lambda q:(q[0]=='across',q[1])) if s is None else run(t,c,s)
            v=[k[3] for k in q[3] if abs(k[0])<20]; o.append(f"{'charge' if c else 'walk'}{' STOP' if s is not None else ''}: {q[0]} at {q[1]:.0f} deg {q[2]:.1f}s speed {np.mean(v) if v else 0:.0f} r {np.mean([k[1] for k in q[3]]):.0f}")
        print(f'{t:10}',' | '.join(o))

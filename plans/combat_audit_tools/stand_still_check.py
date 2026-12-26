# BALL BOWL middle, all 8 types standing / turning slowly / walking: does the pose jitter? (stag 2026-12-26: leaned left / right by turns). Run from repo root.
import sys; A=sys.argv[1:]; sys.argv=['x']; exec(open('plans/combat_audit_tools/bowl_pulse_check.py').read().split("if __name__=='__main__'")[0])
import re; src2=open('plans/combat_audit_tools/bowl_pulse_check.py').read(); acc=re.search(r"acc=(.*?); *R=\[\]|acc=(.*)",src2)
def idle(t,x,z,rot,n=240,drive=0.,turn=0.,rec=None):
    b=ns['Beetle'](x,z,rot,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(x,z))+1.; b.on_ground=True; b.active=True; st=ns['BEETLE_TYPE_STATS'][b.horn_type_id]; R=[]
    for s in range(n):
        b._own_v0=(b.vx,b.vz); b.forward_bonus=0.; b.rotation+=turn*DT; b.turn_input_rate=turn
        if drive: f=ns['MOVE_FORCE']*st['accel']/st['weight']*drive*(0. if b.airborne_h else 1.); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns['apply_bowl_slide'](b,P)
        ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
        b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        R.append((b.x,b.y,b.z,math.degrees(b.pitch),math.degrees(b.roll),b.slope_gx,b.slope_gz,b.air_gap,b.vy,math.degrees(b.pitch_velocity),low,horn-body,b.vx,b.vz))
    return np.array(R,float)
if __name__=='__main__' and not (A and A[0]=='lib'):
    rng=np.random.default_rng(1)
    q=np.arange(-30,31,6.); print('ground height in the middle:',sorted({round(float(ns['_bowl_ground'](x,z)[0]),3) for x in q for z in q if math.hypot(x,z)<27}),' game floor table:',sorted({round(float(E0[int(x+63.5),int(z+63.5)]),3) for x in q for z in q if math.hypot(x,z)<27}))
    for t in ('stag','rhino','hercules','scorpion','atlas','bombardier','spider','giraffe'):
        for nm,k in(('still',{}),('slow turn',dict(turn=1.)),('walk',dict(drive=1.))):
            W=[]
            for i in range(14):
                r,a=rng.uniform(0,20),rng.uniform(0,6.28); R=idle(t,r*math.cos(a),r*math.sin(a),rng.uniform(0,6.28),n=150 if nm!='walk' else 90,**k)[60:]; W.append((np.ptp(R[:,1]),np.ptp(R[:,3]),np.ptp(R[:,4]),np.abs(np.diff(R[:,3])).max(),np.hypot(np.ptp(R[:,0]),np.ptp(R[:,2])),R[:,1].mean(),math.hypot(R[:,0].mean(),R[:,2].mean())))
            W=np.array(W); j=int(W[:,1].argmax()); print(f"{t:10} {nm:9} worst: height {W[:,0].max():.2f} nose {W[:,1].max():.2f} side {W[:,2].max():.2f} deg, one step {W[:,3].max():.2f} | spots that wobble {int((W[:,1:3].max(1)>.15).sum())}/14 | y {W[:,5].min():.2f}..{W[:,5].max():.2f} worst at r {W[j,6]:.0f}",flush=True)

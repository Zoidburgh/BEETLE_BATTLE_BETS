# As horn_down_check, but turned away from straight up the wall (or with the horn swung to the side): does the lowered horn turn the body / slide it? No keys. Run from repo root. `show` = trace.
import sys; W='show' in sys.argv; exec(open('plans/combat_audit_tools/horn_down_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
def wipe(t,x,yaw,hy=0.,n=180,show=False):
    b=mk(t,x,0.,yaw); b.horn_pitch=.3; b.horn_yaw=hy
    for _ in range(60):
        if not step(b,t,0,0): return None
    x0,z0,r0=b.x,b.z,b.rotation
    for s in range(n):
        b.horn_pitch=max(LOW[t],b.horn_pitch-2.*DT)
        if not step(b,t,0,0): return None
        if show and s%6==0: print('    horn %4.0f yaw %.1f moved %.2f spin %.2f v %.2f %.2f gap %.2f | pitch %.1f roll %.1f rear %s nose_v %s hold %s %s'%(math.degrees(b.horn_pitch),math.degrees(b.rotation),math.hypot(b.x-x0,b.z-z0),b.angular_velocity,b.vx,b.vz,b.air_gap,math.degrees(b.pitch),math.degrees(b.roll),tuple(round(math.degrees(v),1) for v in b._rear_off),tuple(round(v,2) for v in b._nose_v),b._claws_hold,b._tr_rear))
    return math.degrees(b.rotation-r0),math.hypot(b.x-x0,b.z-z0)
if __name__=='__main__':
    for t in('rhino','hercules','stag','atlas','scorpion'):
        for m in(.36,.9,1.73,2.4):
            o=[]
            for a in(10,25,45,70):
                bend(m); r=[wipe(t,x,math.radians(a)) for x in(-12.,-8.,-5.)]; r=[q for q in r if q]; o.append('%d: turns %3.0f moves %.1f'%(a,max(abs(q[0]) for q in r),max(q[1] for q in r)))
            for hy in(-.45,):
                bend(m); r=[wipe(t,x,0.,hy) for x in(-12.,-8.,-5.)]; r=[q for q in r if q]; o.append('horn swung: turns %3.0f moves %.1f'%(max(abs(q[0]) for q in r),max(q[1] for q in r)))
            print('%-9s wall %2.0f | facing off by '%(t,math.degrees(math.atan(m))),' | '.join(o))
    if W: bend(1.73); print('trace rhino 25'); wipe('rhino',-8.,math.radians(25),0.,120,True)

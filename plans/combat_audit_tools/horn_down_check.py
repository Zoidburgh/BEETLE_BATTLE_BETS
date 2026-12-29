# Standing still (no walk / turn keys) facing up a wall or the ball bowl's rim: the horn goes down onto the ground ahead and stays. Does the body slide? Run from repo root. `show` = trace.
import sys,os; SHOW='show' in sys.argv; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
P['CLAW_GRIP']=float(os.environ.get('CLAW','.8'))
LOW={'rhino':-.087,'hercules':.035,'stag':.035,'atlas':-.698,'scorpion':.035}
load('slope_test')
def bend(m):
    X=np.arange(128)-63.5; h=np.maximum(0.,m*X)
    for n in('floor_height_np','floor_height_ext_np','terrain_feet_np'): ns[n]=np.repeat(h[:,None],128,1)
def run(t,x,z,yaw,lo,show=False):
    b=mk(t,x,z,yaw); b.horn_pitch=.175; b.horn_yaw=0.
    for _ in range(90):
        if not step(b,t,0,0): return None
    x0,z0=b.x,b.z; a=b.horn_pitch; vm=0
    for s in range(120):
        b.horn_pitch=max(lo,b.horn_pitch-2.*DT)
        if not step(b,t,0,0): return None
        vm=max(vm,math.hypot(b.vx,b.vz))
        if show and s%5==0: print('    horn %4.0f | moved %.2f v %.2f %.2f gap %.2f | pitch %.1f rear %s hold %s grip %.2f feet %.2f %s'%(math.degrees(b.horn_pitch),math.hypot(b.x-x0,b.z-z0),b.vx,b.vz,b.air_gap,math.degrees(b.pitch),tuple(round(math.degrees(v),1) for v in b._rear_off),getattr(b,'_claws_hold',None),ns['_claw_grip'](b),b._feet_down,b._tr_rear))
    return math.hypot(b.x-x0,b.z-z0),vm
if __name__=='__main__':
    for t in ('rhino','hercules','stag','atlas','scorpion'):
        load('slope_test')
        for m in(.36,.9,1.73,2.4):
            o=[]
            for x in(-16.,-13.,-10.,-7.,-4.): bend(m); r=run(t,x,0.,0.,LOW[t]); o.append('%.0f: %s'%(x,'fell' if r is None else '%.1f (%.1f/s)'%r))
            print('%-9s wall %2.0f deg | start: slid (fastest) '%(t,math.degrees(math.atan(m))),' | '.join(o))
        load('ballbowl'); H=ns['floor_height_np']; o=[]
        for x in range(20,62,4):
            if H[int(x+64),64]>-500: r=run(t,float(x),.5,0.,LOW[t]); o.append('%d: %s'%(x,'fell' if r is None else '%.1f (%.1f/s)'%r))
        print('%-9s ball bowl, facing out | '%t,' | '.join(o))
    if SHOW:
        load('slope_test')
        bend(1.73); print('trace rhino wall 60, -10'); run('rhino',-10.,0.,0.,-.087,True); run('rhino',-7.,0.,0.,-.087,True)

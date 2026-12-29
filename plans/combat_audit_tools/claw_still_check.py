# Standing with no keys all over slope_test: does it come to rest? Bobbing (height, lean) and drifting in the last 2 of 5 s, grip off / on, and the poses the user saved. Run from repo root.
import sys,os; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test'); H=ns['floor_height_np']
def rest(t,x,z,yaw,pose=None,n=300,show=0):
    b=mk(t,x,z,yaw)
    if pose: b.y,b.pitch,b.roll=pose
    q=[]
    for s in range(n):
        if not step(b,t,0,0): return None
        q.append((b.x,b.y,b.z,math.degrees(b.pitch),math.degrees(b.roll),b.air_gap,b.vy,b._feet_down,ns['_claw_grip'](b)))
        if show and s>=n-show: print('   ',' '.join('%7.2f'%v for v in q[-1]),b.airborne_h,b.feet_off,getattr(b,'_tr_rear',None))
    a=np.array(q[-120:]); d=np.abs(np.diff(a[:,1])).sum()/2, np.abs(np.diff(a[:,3:5],axis=0)).sum()/2, math.hypot(a[-1,0]-a[0,0],a[-1,2]-a[0,2])/2, np.hypot(np.diff(a[:,0]),np.diff(a[:,2])).sum()/2
    return d
if __name__=='__main__':
    for g in(0.,.8):
        P['CLAW_GRIP']=g
        for nm,p in(('log 1',(2.844,24.508,.3378,(16.45,.6511,-.1355))),('log 2',(5.134,-30.404,2.8029,(4.328,-.0496,.2016)))):
            print('grip',g,nm,'per second: height %.2f, lean %.1f deg, drift %.2f, path %.2f'%(rest('rhino',p[0],p[1],p[2],p[3],show=8 if nm=='log 1' else 0) or (9,9,9,9)))
    rng=np.random.default_rng(3); sp=[]
    while len(sp)<60:
        x,z=rng.uniform(-45,45,2)
        if H[int(x+64),int(z+64)]>-500 and abs(H[int(x+64)-3:int(x+64)+4,int(z+64)-3:int(z+64)+4]-H[int(x+64),int(z+64)]).max()>1.: sp.append((x,z,rng.uniform(-3.1,3.1)))
    for t in('rhino','hercules'):
        for g in(0.,.8):
            P['CLAW_GRIP']=g; r=[rest(t,*q) for q in sp]; k=[(q,v) for q,v in zip(sp,r) if v]; a=np.array([v for _,v in k])
            print(t,'grip',g,'| stays on',len(k),'| bobs (>.5/s up+down)',int((a[:,0]>.5).sum()),'rocks (>5 deg/s)',int((a[:,1]>5).sum()),'drifts (>.3/s)',int((a[:,2]>.3).sum()),'| worst bob:',[tuple(round(float(c),2) for c in k[i][0])+tuple(round(float(c),2) for c in k[i][1]) for i in np.argsort(-a[:,0])[:4]])

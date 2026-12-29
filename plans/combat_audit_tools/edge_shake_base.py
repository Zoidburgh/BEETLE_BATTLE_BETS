# Base of edge_shake_check.py; run alone: which standing spots at a round rim never come to rest.
import sys; A=sys.argv[1:]; sys.argv=['x','rhino']; exec(open('plans/combat_audit_tools/edge_fall_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
_bd=board
def board(k): N['floor_height_np']=np.where(np.hypot(GX,GZ)<=32,0.,-1000.).astype(np.float32)
W=[]
if '_lean_on_flat' in N:
    _l=N['_lean_on_flat']
    def ll(b,dt):
        r=_l(b,dt); W.append((math.degrees(getattr(b,'slope_pitch',0)),math.degrees(getattr(b,'slope_roll',0)),b.airborne_h,round(b.air_gap,1),b.on_ground)); return r
    N['_lean_on_flat']=ll
def jit(t,yaw,r,ang,spin=0.,walk=0.,secs=2.):
    """height / tilt reversals per second after settling"""
    x,z=r*math.cos(ang),r*math.sin(ang); W.clear()
    if spin:
        _d=globals()['DRIVE']
    R,P_=run(t,'round',LIP-x,yaw,walk,secs=secs,z=z)
    q=R[40:]
    if len(q)<20 or P_[-1][0]<-1: return None,R,P_
    dy=np.diff(q[:,1]); dt=np.degrees(np.diff(q[:,3]))+0; dr=np.degrees(np.diff(q[:,4])); T=len(dy)/60
    fl=lambda d,m: ((np.sign(d[1:])*np.sign(d[:-1])<0)&(np.abs(d[1:]-d[:-1])>m)).sum()/T
    return (np.ptp(q[-60:,1]),fl(dy,.1),max(np.ptp(np.degrees(q[-60:,3])),np.ptp(np.degrees(q[-60:,4]))),np.abs(dy).sum()/T),R,P_
if __name__=='__main__' and not A:
    for t in('rhino','stag','spider'):
        n=bad=0; L=[]
        for r in np.arange(20.,33.,1.):
            for y in np.linspace(-PI,PI,16,endpoint=False):
                j,_,_=jit(t,y,r,PI/2+.035,secs=1.8)
                if j is None: continue
                n+=1; L.append((j,r,math.degrees(y)))
        L.sort(key=lambda l:-l[0][3]); print(t,'standing spots',n,'| still moving (>.3 voxel or >2 deg in the last second):',sum(l[0][0]>.3 or l[0][2]>2 for l in L))
        for l in L[:5]: print('   r %.0f yaw %4.0f: height swing %.1f, reversals/s %.0f, tilt swing %.0f deg, up+down %.1f voxels/s'%(l[1],l[2],*l[0]))

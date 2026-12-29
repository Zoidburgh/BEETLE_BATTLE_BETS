# Small hops / tilt jerks of a beetle turning at or walking along a round flat rim. BP_SRC=<source> to compare. Run from repo root.
import sys; exec(open('plans/combat_audit_tools/edge_shake_base.py',encoding='utf-8').read().split("if __name__=='__main__' and not A")[0])
MODE=dict(turn=0.,along=0.)
def DRIVE(b,walk):
    if MODE['turn']:
        r=math.hypot(b.x,b.z); b.x*=MODE['r']/r; b.z*=MODE['r']/r; b.vx=b.vz=0.; b.rotation+=MODE['turn']*DT
    if MODE['along']:
        a=math.atan2(b.z,b.x); b.rotation=a+PI/2+MODE.get('off',0.); s=MODE['along']; b.vx,b.vz=-math.sin(a)*s,math.cos(a)*s
        r=math.hypot(b.x,b.z); b.x*=MODE['r']/r; b.z*=MODE['r']/r
def score(R,P_):
    q=R[20:]
    if len(q)<20: return None
    d=np.diff(q[:,1]); a=np.hypot((np.diff(q[:,3])+PI)%(2*PI)-PI,(np.diff(q[:,4])+PI)%(2*PI)-PI)*57.3; T=len(d)/60; rev=(np.sign(d[1:])*np.sign(d[:-1])<0)&(np.abs(d[1:]-d[:-1])>.3)
    acc=np.degrees(np.hypot(np.diff(q[:,3],2),np.diff(q[:,4],2)))
    return np.abs(d).sum()/T,rev.sum()/T,(np.abs(d)>.4).sum()/T,acc.mean(),(acc>1.5).sum()/T,P_[-1][0]<-1
for t in('rhino','stag'):
    print(t,'(up+down voxels/s | reversals/s | jumps >.4 per s | mean tilt jerk deg | jerks >1.5 deg per s | fell)')
    for nm,m in (('turning 2 rad/s',dict(turn=2.,along=0.)),('along the rim',dict(turn=0.,along=9.)),('along, nose 30 out',dict(turn=0.,along=9.,off=-.5))):
        for r in ((15.,24.,25.7,27.,28.5,30.) if m['along'] else (22.,24.,25.7,27.)):
            MODE.clear(); MODE.update(m); MODE['r']=r; R,P_=(run(t,'round',LIP-.9*-1 if 0 else LIP+.9,0.3,1.,secs=4.,z=r) if m['turn'] else run(t,'round',LIP-.0,0.,1.,secs=4.,z=r)); s=score(R,P_)
            if s: print('  %-19s r %4.1f: %5.1f | %4.1f | %4.1f | %.2f | %4.1f | %s'%(nm,r,*s))

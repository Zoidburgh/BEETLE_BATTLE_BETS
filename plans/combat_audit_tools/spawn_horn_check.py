# HORN UNDER THE SPAWN: somebody stands there or pushes in with a raised horn while a beetle comes together. How far is that one shoved out in its first solid step
# (the stutter), and later? BP_SRC=<source> to compare. Run from repo root.
import sys; s=open('plans/combat_audit_tools/spawn_drop_check.py',encoding='utf-8').read().rsplit("if __name__",1)[0]
s=s.replace("tr.append((s,","STEP[0]=s+1; tr.append((s,"); sys.argv=['x']; STEP=[0]; exec(s); PUSH=N['_spawn_air_push']; MOVE=N['_move_apart']; JUMPS=[]
def move(b1,b2,way,*a,**k):
    p=(b1.x,b1.y,b1.z); r=MOVE(b1,b2,way,*a,**k); JUMPS.append((STEP[0],math.dist(p,(b1.x,b1.y,b1.z)))); return r
N['_move_apart']=move
def camp(tv,d,horn,walk):
    JUMPS.clear(); STEP[0]=0
    def push(slot,w,dt,p): N['beetles'][1].horn_pitch=horn; PUSH(slot,w,dt,p)
    N['_spawn_air_push']=push; drop('rhino',tv,d,0.,3.14,walk=walk,secs=.5)
    return sum(v for k,v in JUMPS if k==0),max([v for k,v in JUMPS if k>0] or [0.]),sum(v>.3 for k,v in JUMPS if k>0)
if __name__=='__main__':
    q=np.array([camp(tv,d,h,w) for tv in('rhino','hercules') for h in(.2,.7) for d in(3.,10.,18.,24.) for w in(1.,0.)])
    print('%d drops | shoved more than 0.3 voxels in the first step: %d, most %.1f | later: such jumps per drop %.1f, biggest %.1f'%(len(q),(q[:,0]>.3).sum(),q[:,0].max(),q[:,2].mean(),q[:,1].max()))

# Random tumbles at a straight rim: pops, hanging, clipping, cost of the edge look. BP_SRC=<source> to compare. Run from repo root.
import sys,os,time; sys.argv=['x','rhino']; exec(open('plans/combat_audit_tools/edge_fall_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
board('edge'); rg=random.Random(5); R=[]; tm=[]
if NEW():
    _l=N['_edge_look']
    def lk(b):
        h=getattr(b,'_edge_seen',None); f=h is None or h['step']!=N['physics_frame']; t0=time.perf_counter(); o=_l(b)
        if f: tm.append(time.perf_counter()-t0)
        return o
    N['_edge_look']=lk
for i in range(240):
    t=rg.choice(('rhino','hercules','stag','scorpion','spider','giraffe','atlas','bombardier')); a=(t,rg.uniform(-5,9),rg.uniform(-PI,PI),rg.uniform(-PI,PI),rg.uniform(-PI,PI)); vy=rg.choice((0.,-20.,-50.)); vx=rg.choice((-10.,0.,10.)); REC.clear()
    P_=go(*a,vy=vy,vx=vx,secs=3.); L=np.array(REC,float); y=[p[0] for p in P_]
    top=max([0]+[y[min(len(y)-1,j+12)]-y[j] for j in range(len(y))]); e=P_[-1]; fell=e[0]<-5
    dv=np.abs(np.diff(L[:,3:5],axis=0)); dv=np.minimum(dv,2*PI-dv); hang=not fell and e[4]>LIP and e[0]<0
    R.append((bobs(P_,1.5),top,len(P_)/60,fell,hang,(np.array(L[5:,9])>1.).mean() if len(L)>6 else 0,a,vy,vx,dv.max()*57.3))
n=len(R); print('%d tumbles | up again 2+ times %d, once %d | lifted >4 in .2 s: %d (most %.1f) | fell %d, over 1.5 s: %d | still hanging after 3 s: %d | >1 voxel in the board %.1f%% of steps | biggest turn in one step %.0f deg'%(n,sum(r[0]>1 for r in R),sum(r[0]==1 for r in R),sum(r[1]>4 for r in R),max(r[1] for r in R),sum(r[3] for r in R),sum(r[3] and r[2]>1.5 for r in R),sum(r[4] for r in R),100*np.mean([r[5] for r in R]),max(r[9] for r in R)))
for r in sorted(R,key=lambda r:-(r[4]*50+r[0]*10+r[1]))[:6]: print(r[0],round(r[1],1),round(r[2],1),r[3],'HANGS' if r[4] else '',r[6][0],[round(float(q),2) for q in r[6][1:]],r[7],r[8])
if tm: print('edge look: %.0f us typical, %.0f worst 1%%'%(np.median(tm)*1e6,np.percentile(tm,99)*1e6))

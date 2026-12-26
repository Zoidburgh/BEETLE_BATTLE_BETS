# Sudden pushes when turning / walking into someone: stutter, leg voxels overlapping, body or horn overlapping, cost. BP_SRC=<source> to compare. Run from repo root.
import sys,time; sys.argv=['x']
exec(open('plans/combat_audit_tools/hit_jitter_check.py').read().rsplit("if __name__=='__main__'",1)[0])
oh=ns['beetle_hit']; PVX=ns['_placed_voxels']; C=[]; T=[]
def bh(a,v,*k):
    t=time.perf_counter(); oh(a,v,*k); T.append(time.perf_counter()-t); A,V=PVX(a),PVX(v); s=(abs(A[:,None]-V[None]).max(2)<.5); i,j=np.nonzero(s)
    C.append((len(set(i)),bool(len(i)) and bool((~ns['_is_leg'](a,A[i])&~ns['_is_leg'](v,V[j])).any())))
ns['beetle_hit']=bh
for mode in('turn into','walk + turn','both push'):
    C.clear();T.clear(); B=np.concatenate([press(ta,tv,f,mode,1) for ta,tv in(('rhino','rhino'),('stag','hercules')) for f in(0.,1.6)]); M=B[:,:,:3].max(2); c=np.array(C,float)
    print(f"{mode:12} stutter YOU {100*(M[:,0,1]>.1).mean():.1f}% THEM {100*(M[:,1,1]>.1).mean():.1f}% | leg voxels overlapping: in {100*(c[:,0]>0).mean():.1f}% of steps, most {c[:,0].max():.0f} | body or horn {100*c[:,1].mean():.1f}% | cost usual {np.median(T)*1e3:.2f} ms, 99% {np.percentile(T,99)*1e3:.1f}")

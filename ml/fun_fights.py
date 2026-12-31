"""Ranks the recorded fights of all training runs by how spectacular they are (first try, 2027-01-01). From the repo: python -m ml.fun_fights
Top speeds far above ~120 are single jumps in the position, not running: look at those as possible holes in the physics."""
import glob,os,numpy as np
R=32.
rows=[]
for p in sorted(glob.glob('../ml_runs/*/fights/*.npz')):
    q=np.load(p); run=p.replace('\\','/').split('/')[2]
    for i in range(6):
        if f'fight{i}' not in q: continue
        a=q[f'fight{i}']; e=int(q['ends'][i]) if i<len(q['ends']) else None
        x,y,z,rot,pit,rol=[a[:,:,k] for k in range(6)]; r=np.hypot(x,z); T=len(a)/60
        on=np.minimum.accumulate(y>-1.5,axis=0)          # until it is gone
        high=[float(np.where(on[:,b],y[:,b],0).max()) for b in (0,1)]
        spin=[float(np.abs(np.diff(np.unwrap(pit[:,b]))).sum()+np.abs(np.diff(np.unwrap(rol[:,b]))).sum())/6.283 for b in (0,1)]
        fell=[bool((y[:,b]<-4).any()) for b in (0,1)]
        out=[(r[:,b]>R)&on[:,b] for b in (0,1)]
        saves=[0 if fell[b] else int((np.diff(out[b].astype(int))==-1).sum()) for b in (0,1)]
        far=max(float(np.hypot(np.diff(x[:,b][::1])[on[1:,b]],np.diff(z[:,b])[on[1:,b]]).max(initial=0)*60) for b in (0,1))
        rows.append(dict(run=run,stage=os.path.basename(p)[:3],fight=i,sec=T,high=max(high),spin=max(spin),both=all(fell),saves=max(saves),speed=far))
print(len(rows),'recorded fights')
A={k:np.array([r[k] for r in rows],float) for k in ('sec','high','spin','both','saves','speed')}
for k in ('high','spin','speed','sec'): print(k,'usual %.1f, top tenth from %.1f, most %.1f'%(np.median(A[k]),np.quantile(A[k],.9),A[k].max()))
print('both gone',int(A['both'].sum()),' winner was over the edge and came back',int((A['saves']>0).sum()))
rank=lambda v:v.argsort().argsort()/len(v)
score=rank(A['high'])+rank(A['spin'])+.7*rank(A['speed'])+.6*(A['saves']>0)+.5*A['both']-.3*(A['sec']>14)
for i in score.argsort()[::-1][:8]:
    r=rows[i]; print('%.2f %s stage %s fight %d: %.0f s, high %.0f, turned over %.1f x, top speed %.0f%s%s'%(score[i],r['run'],r['stage'],r['fight'],r['sec'],r['high'],r['spin'],r['speed'],', both gone' if r['both'] else '',', saved itself at the edge' if r['saves'] else ''))
i=score.argsort()[0]; r=rows[i]; print('dullest:',r)

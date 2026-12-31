"""Can the trainer's second net (its guess who wins) find comebacks? 78 fights of the best brain against itself. From the repo: python -m ml.surprise_check"""
import sys,glob,numpy as np,time,multiprocessing as mp
sys.path.insert(0,'.')
P=sorted(glob.glob('../ml_runs/m4_both/brains/*.npz'))[-1]
def job(seeds):
    from ml.fight import Fight; from ml.brain import Brain,load
    f=Fight(); br=Brain(load(P)); va=Brain(load(P,'v')); out=[]
    for s in seeds:
        r=np.random.default_rng(s); k=[('rhino','rhino'),('stag','rhino'),('rhino','stag'),('stag','stag')][s%4]; f.start(r,k); e=None; v=[]; z=np.zeros(4,int)
        while e is None:
            x=[f.see(i) for i in (0,1)]
            if f.fell is None: v.append((float(va.out(x[0])[0])-float(va.out(x[1])[0]))/2)
            e=f.play([z if f.fell==i else br.act(x[i],r)[0] for i in (0,1)])
        out.append((s,k,e,f.fell,np.array(v)))
    return out
if __name__=='__main__':
    t=time.time()
    with mp.Pool(2) as Q: R=[q for a in Q.map(job,[range(500000+i,500080,2) for i in (0,1)]) for q in a]
    R=[q for q in R if q[3] is not None]; print(len(R),'fights',round(time.time()-t),'s')
    for back in (30,20,10,5,2):
        g=[(q[4][-back],q[3]) for q in R if len(q[4])>back]; print(f'{back/10:.1f} s before the fall: right about who wins {np.mean([(v>0)==(fell==1) for v,fell in g]):.0%} of {len(g)}')
    L=[]
    for s,k,e,fell,v in R:
        w=v if fell==1 else -v                      # as the winner sees it
        i=int(w.argmin()); L.append((float(-w.min()),s,k,len(v)/10,(len(v)-i)/10,float(np.abs(np.diff(v)).max())))
    L.sort(reverse=True); print('how far behind the winner once was: usual %.2f, top tenth %.2f'%(np.median([l[0] for l in L]),np.quantile([l[0] for l in L],.9)))
    for l in L[:5]: print('comeback: winner was at -%.2f, seed %d %s-%s, fight %.1f s, turned %.1f s before the end, biggest single swing %.2f'%(l[0],l[1],*l[2],*l[3:]))

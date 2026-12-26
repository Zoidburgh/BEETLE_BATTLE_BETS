# S4: which measure of "which way is out" is right? Judge = the true shortest way to slide the two drawn shapes apart (brute force).
# patch = today's (middles of the two patches within 4 voxels); faces r = open faces of the voxels within r of the touching ones.
# Run from repo root: python plans/combat_audit_tools/hit_direction_truth.py [number of touches]
import sys; N=int((sys.argv[1:] or ['60'])[0]); sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
g=(1+5**.5)/2; K=np.arange(200)+.5; ph=np.arccos(1-2*K/200); th=2*np.pi*K/g; DIR=np.stack([np.cos(th)*np.sin(ph),np.cos(ph),np.sin(th)*np.sin(ph)],1)
def apart(A,V,d,R=1.2):       # how far A must slide along each direction until nothing is within R
    D=(A[:,None]-V[None]).reshape(-1,3); D=D[(D**2).sum(1)<400]; b=D@d.T; c=(D**2).sum(1)[:,None]-R*R; q=b*b-c; o=[]
    for k in range(len(d)):
        m=q[:,k]>0; r=np.sqrt(q[m,k]); lo,hi=-b[m,k]-r,-b[m,k]+r; t=0.
        while True:
            w=(lo<t+1e-6)&(hi>t+1e-6)
            if not w.any(): break
            t=hi[w].max()
        o.append(t)
    return np.array(o)
def faces(X,X0,pts,r):         # sum of open faces of the voxels of X within r of the touching ones
    S={tuple(q) for q in X0}; n=np.zeros(3); m=((X[:,None]-pts[None])**2).sum(2).min(1)<=r*r
    for q in X0[m]:
        for e in((1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)):
            if (q[0]+e[0],q[1]+e[1],q[2]+e[2]) not in S: n+=e
    return n
def unit(n): l=np.linalg.norm(n); return n/l if l>.05 else None
def measures(a,v):
    A0,V0=vox(a),vox(v); A,V=A0+frac(a),V0+frac(v); d2=((A[:,None]-V[None])**2).sum(2); i,j=np.where(d2<=1.44)
    if not len(i): return None
    i,j=np.unique(i),np.unique(j); cp=((A[i].mean(0)+V[j].mean(0))/2); o={}
    m=[Q[((Q-cp)**2).sum(1)<16] for Q in(A,V)]; o['patch (today)']=unit(m[0].mean(0)-m[1].mean(0)) if len(m[0]) and len(m[1]) else None
    for r in(0.,1.1,1.5,2.1): o[f'faces {r}']=unit((unit(faces(V,V0,V[j],r)) if unit(faces(V,V0,V[j],r)) is not None else 0)-(unit(faces(A,A0,A[i],r)) if unit(faces(A,A0,A[i],r)) is not None else 0)+np.zeros(3))
    return A,V,o
if __name__=='__main__':
    rng=random.Random(4); R=collections.defaultdict(list); n=0; B=collections.defaultdict(list)
    while n<N:
        ta,tv=rng.choice(list(TID)),rng.choice(list(TID)); a,v=mk(ta,0,0,rng.uniform(-3,3),5),mk(tv,0,0,rng.uniform(-3,3),6)
        for b,t in((a,ta),(v,tv)): s=ST[TID[t]]; b.horn_pitch=math.radians(rng.uniform(s['pitch_dn'],s['pitch_up'])); b.horn_yaw=math.radians(rng.uniform(s['yaw_min'],s['yaw_max']))
        h=rng.uniform(-3.1,3.1); D=45.; v.y+=rng.uniform(-1,3)
        while D>4:
            v.x,v.z=D*math.cos(h),D*math.sin(h); q=measures(a,v)
            if q: break
            D-=.5
        else: continue
        A,V,o=q; n+=1; T=apart(A,V,DIR); best=max(T.min(),.05); near=DIR[T<=best*1.3+.1]   # every direction that is nearly as short counts as right
        thin=n
        for k,d in o.items():
            if d is None: R[k].append((np.nan,np.nan)); continue
            t=apart(A,V,d[None])[0]; R[k].append((math.degrees(math.acos(min(1,(near@d).max()))),t-best))
    for k,x in R.items(): x=np.array(x); print(f"{k:14} off by avg {np.nanmean(x[:,0]):4.0f} deg, more than 45 deg: {np.nansum(x[:,0]>45):.0f}/{len(x)}, no direction {np.isnan(x[:,0]).sum()} | slides {np.nanmean(x[:,1]):.2f} voxels further than the shortest way")

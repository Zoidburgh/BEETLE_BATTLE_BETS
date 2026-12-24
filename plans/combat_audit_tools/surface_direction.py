import sys,warnings,collections,time as TT; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# which direction estimate really separates two touching beetles? truth = brute force horizontal exit
rng=np.random.default_rng(int(sys.argv[2])); ANG=np.linspace(-PI,PI,36,endpoint=False); t0=TT.time(); R=collections.defaultdict(list); Y=collections.defaultdict(list); n=0; back=0
def gap(A,V,u,d): return ((A[:,None]+np.array([u[0]*d,0,u[1]*d])-V[None])**2).sum(2).min()
def exitd(A,V,u):
    for d in np.arange(0,9,.5):
        if gap(A,V,u,d)>.82**2: return d
    return 9.
while TT.time()-t0<100:
    ta,tv=rng.choice(list(TID),2); th=rng.uniform(-PI,PI); off=rng.uniform(-9,9); v=mk(tv,0,0,rng.uniform(-PI,PI),6); a=mk(ta,0,0,th,5); a.horn_pitch=rng.uniform(0,.7)
    if rng.random()<.4: v.pitch,v.roll=rng.uniform(-.8,.8,2); v.y=float(-min(0,vox(v)[:,1].min()))
    V=vox(v)+frac(v); ok=False
    for d in np.arange(44,8,-.5):     # drive in until first touch, then a random bit deeper
        a.x=-d*math.cos(th)-off*math.sin(th); a.z=-d*math.sin(th)+off*math.cos(th); A=vox(a)+frac(a)
        if ((A[:,None]-V[None])**2).sum(2).min()<=.82**2: ok=True; break
    if not ok: continue
    d-=rng.choice([0,.5,1.,2.]); a.x=-d*math.cos(th)-off*math.sin(th); a.z=-d*math.sin(th)+off*math.cos(th); A=vox(a)+frac(a)
    sv={tuple(np.floor(p)) for p in V}; A1=np.array([p for p in A if tuple(np.floor(p)) not in sv]) # one owner per cell
    d2=((A1[:,None]-V[None])**2).sum(2); i,j=np.where(d2<=1.44)
    if not len(i): continue
    cp=((A1[i]+V[j])/2).mean(0); n+=1
    far=A[((A-cp)**2).sum(1)<400]; W=V[((V-cp)**2).sum(1)<400]
    e=np.array([exitd(far,W,(math.cos(t),math.sin(t))) for t in ANG]); best=e.min(); good=ANG[e<=best+.25]; tb=math.atan2(np.sin(good).sum(),np.cos(good).sum())
    def loc(P,r): 
        w=P[((P-cp)**2).sum(1)<r*r]; return (cp-w.mean(0)) if len(w) else np.zeros(3)
    C={'center':np.array([a.x-v.x,0,a.z-v.z])}
    for r in(3,4,6,8): C[f'both r{r}']=loc(V,r)-loc(A1,r); 
    C['victim r6']=loc(V,6); C['pair dirs']=(A1[i]-V[j]).mean(0)
    for k,q in C.items():
        L=math.hypot(q[0],q[2])
        if L<.05: q=C['center']; L=math.hypot(q[0],q[2])
        u=(q[0]/L,q[2]/L); da=abs((math.atan2(u[1],u[0])-tb+PI)%(2*PI)-PI); R[k].append((exitd(far,W,u)-best,math.degrees(da)))
        arm=lambda uu:(cp[0]-v.x)*-uu[1]-(cp[2]-v.z)*-uu[0]
        tr=arm((math.cos(tb),math.sin(tb)))
        if abs(tr)>2: Y[k].append(arm(u)*tr<0)
print('contacts',n)
for k,v in R.items(): v=np.array(v); print(f"{k:10s} extra distance to separate p50/90 {np.percentile(v[:,0],[50,90]).round(1)} | angle off best p50/90 {np.percentile(v[:,1],[50,90]).round(0)} | turns victim the wrong way {100*np.mean(Y[k]):.0f}%")

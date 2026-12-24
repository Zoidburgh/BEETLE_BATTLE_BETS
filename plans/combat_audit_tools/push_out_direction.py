import sys,warnings,collections; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# posed horn-in-body overlaps: does the shaft push (old: away from the foot-level center) point OUT of the drawn body?
cp=ns['closest_point_on_segment']; cs2=ns['closest_points_between_segments']; rng=np.random.default_rng(4)
ANG=np.linspace(-PI,PI,24,endpoint=False)
def exitd(H,core,u):   # how far must the body move along u until no shared cell
    for d in np.arange(0,16,1.):
        s=np.round(core+np.array([u[0]*d,0,u[1]*d])); 
        if not ({tuple(p) for p in s}&H): return d
    return 16.
out=collections.defaultdict(list)
for tb,(lo,hi) in {'level':(0,.05),'tilt 20-45':(.35,.8),'tilt 45-80':(.8,1.4)}.items():
    n=0
    while n<70:
        ta,tv=rng.choice(list(TID),2); th=rng.uniform(-PI,PI); d=rng.uniform(8,24); off=rng.uniform(-9,9)
        v=mk(tv,0,0,rng.uniform(-PI,PI),6); a=mk(ta,-d*math.cos(th)-off*math.sin(th),-d*math.sin(th)+off*math.cos(th),th,5); a.horn_pitch=rng.uniform(0,.7)
        m=rng.uniform(lo,hi); u=rng.uniform(-PI,PI); v.pitch=m*math.cos(u); v.roll=m*math.sin(u)
        if hi>.1:
            v.y=0; v.y=float(-min(0,vox(v)[:,1].min()))+rng.uniform(0,5)
        keep=GEO[tv]; B=keep[0]; core=B[B[:,0]<3]; GEO[tv]=(core,core[:1]); V=vox(v); GEO[tv]=keep
        A=vox(a); A=A[((A-[a.x,0,a.z])@[math.cos(th),0,math.sin(th)])>4]; Vs={tuple(p) for p in V}; sh=[p for p in A if tuple(p) in Vs]
        if not 4<=len(sh)<=60: continue
        c=np.mean(sh,0); segs=ns['_pair_horn_segments'](a); H={tuple(p) for p in A}
        best=min((cp(*c,*q[:6])+(q,) for q in segs),key=lambda r:r[4]); 
        if best[4]>4.5: continue
        n+=1; x,y,z=best[:3]; px,pz=v.x-x,v.z-z; L=math.hypot(px,pz) or 1
        cap=ns['_body_tilt_segs'](v,[ns['_body_spine_capsule'](v)])[0]; r=cs2(*best[5][:6],*cap[:6]); qx,qz=r[3]-r[0],r[5]-r[2]; M=math.hypot(qx,qz)
        e=[exitd(H,V.astype(float),(math.cos(t),math.sin(t))) for t in ANG]; bestd=min(e)
        eo=exitd(H,V.astype(float),(px/L,pz/L)); s=cp(*c,*cap[:6]); wx,wz=s[0]-x,s[2]-z; W=math.hypot(wx,wz)
        en=exitd(H,V.astype(float),(wx/W,wz/W)) if W>.3 else eo
        out[tb].append((bestd,eo,en,L,max(0,8-L),best[3]))
for k,v in out.items():
    v=np.array(v); print(f"{k:11s} n={len(v)} | shortest way out p50 {np.median(v[:,0]):.0f} | OLD push must travel p50/90 {np.percentile(v[:,1],[50,90])}, never gets out within 16: {(v[:,1]>=16).sum()} | from drawn SPINE p50/90 {np.percentile(v[:,2],[50,90])}, never {(v[:,2]>=16).sum()} | old thinks 'not buried' {(v[:,4]<=0).sum()} | skipped as tip {(v[:,5]>.95).sum()}")

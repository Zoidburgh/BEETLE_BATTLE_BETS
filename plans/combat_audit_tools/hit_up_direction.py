# args: tools-dir seed fights. Is the measured up/down part of the surface direction usable? For each real hit on the grounded victim:
# up = unit surface direction's vertical part pushing the victim (+ = up), vs. exact voxel separation direction, vs. contact height on the body, and its jitter step to step.
import sys,warnings; warnings.filterwarnings('ignore'); D_=sys.argv[1]; exec(open(D_+'/sim.py').read())
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
P['KNOCKBACK_GRACE']=.7; obc2=bc; Q=[]; VX=[None]; oc2=contact
def contact(a,v):
    r=oc2(a,v); VX[0]=(r[1]+frac(a),r[2]+frac(v)) if r[0] is not None else None; return r
def bc(a,b,p,**k):
    pre=[(q.vx,q.vz,getattr(q,'knockback_timer',0.)) for q in(a,b)]; s=SF[0]; hp=a.horn_pitch_velocity; vv=[q.vx for q in(a,b)]; obc2(a,b,p,**k)
    if s is None: return
    n=np.array(s[4:7]); L=np.linalg.norm(n)
    if L<.05: return
    n=n/L; A,V=VX[0]                                   # n points victim -> attacker; push on victim is -n
    cp=np.array(s[:3]); A2=A[((A-cp)**2).sum(1)<36]; V2=V[((V-cp)**2).sum(1)<36]
    # brute force: which small shift of the victim opens the overlap/contact fastest (13x7 directions)
    best=None
    for el in np.radians(np.arange(-80,81,20)):
        for az in np.radians(np.arange(0,360,30)):
            d=np.array([math.cos(el)*math.cos(az),math.sin(el),math.cos(el)*math.sin(az)])
            g=((A2[:,None]-(V2[None]+1.0*d))**2).sum(2); sc=np.maximum(0,1.2-np.sqrt(g)).sum()
            if best is None or sc<best[0]: best=(sc,d)
    dv=math.hypot(b.vx-pre[1][0],b.vz-pre[1][1])
    Q.append([ns['physics_frame'],dv,-n[1],best[1][1],cp[1]-V[:,1].min(),cp[1]-V2[:,1].mean(),pre[1][2],s[3],b.on_ground and not b.airborne_h,getattr(b,'knockback_timer',0.)==.7,hp])
rng=np.random.default_rng(int(sys.argv[2]))
for m in('ram','lift','both'):
    for ta in TID:
        for tv in('rhino','stag'):
            for i in range(int(sys.argv[3])): ns['physics_frame']+=1000; fight(rng,ta,tv,m,70)
Q=np.array(Q,float); np.save(sys.argv[4]+f'/up{sys.argv[2]}.npy',Q)

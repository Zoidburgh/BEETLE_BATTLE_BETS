import sys,warnings; warnings.filterwarnings('ignore'); T=sys.argv[1]
exec(open(T+'/sim.py').read()); cs=ns['collision_stats']
import time as TT; DD=22
oc=contact; G=[]
def contact(a,v):
    r=oc(a,v)
    if r[0]:
        A,V=r[1],r[2]; th=a.rotation
        sA={tuple(p) for p in A if (p[0]-a.x)*math.cos(th)+(p[2]-a.z)*math.sin(th)>4}
        core={tuple(p) for p in V if (p[0]-v.x)**2+(p[2]-v.z)**2<36}
        G.append(len(sA&core))
    return r
def tiperr(b):
    # analytic tip vs the same point put through the drawing transform (body pitch/roll)
    x,y,z=ns['calculate_horn_tip_position'](b); dx,dy,dz=x-b.x,y-b.y,z-b.z
    X=dx*math.cos(b.pitch)-dy*math.sin(b.pitch); Y=dx*math.sin(b.pitch)+dy*math.cos(b.pitch)
    Y2=Y*math.cos(b.roll)-dz*math.sin(b.roll); Z=Y*math.sin(b.roll)+dz*math.cos(b.roll)
    return math.dist((dx,dy,dz),(X,Y2,Z))
_mk=mk; TR=np.random.default_rng(4)
def mk(t,x,z,r,c):
    b=_mk(t,x,z,r,c)
    if c==6: u=TR.uniform(-PI,PI); m=TR.uniform(.7,1.4); b.pitch=m*math.cos(u); b.roll=m*math.sin(u); b.y=TR.uniform(8,14); b.on_ground=False; b.airborne_h=True; b.vy=12.; b.x+=0
    return b
for k in(0,1):
    TR=np.random.default_rng(4); J=[]
    P['HORN_FOLLOWS_TILT']=k; rng=np.random.default_rng(11); G.clear(); base=dict((q,cs.get(q,0)) for q in('deep_clip_events','shaft_penetration_fixes','shaft_vs_shaft_pushes','horn_crossing_fires')); NC=0;te=[];ty=[];n=0;t0=TT.time()
    for m in('ram','lift','both'):
        for i in range(26):
            rows,a,v=fight(rng,'rhino','rhino',m,40); n+=1
            for r in rows:
                J.append(sum(math.hypot(sum(d for c,q,l,d in r['log'] if c==6 and q=='x' and l>22000),sum(d for c,q,l,d in r['log'] if c==6 and q=='z' and l>22000)) for _ in(0,)))
                NC+= (not r['c']) and J[-1]>.05
                if r['c']:
                    v.pitch,v.roll,v.rotation=r['p'],r['r'],r['rot']; v.x,v.y,v.z=r['v']; te.append(tiperr(v)); ty.append(math.degrees(math.hypot(r['p'],r['r'])))
    c=len(G); d={q:cs.get(q,0)-base[q] for q in base}
    print('HORN_FOLLOWS_TILT',k,'fights',n,'contact steps',c,'|',{q:(x,f'{100*x/c:.1f}%') for q,x in d.items()},'| real horn voxels inside body core: steps>=3:',sum(g>=3 for g in G),'mean %.2f'%np.mean(G),'| victim tilt p50/90',np.round(np.percentile(ty,[50,90])),'tip error voxels p50/90/max',np.round(np.percentile(te,[50,90,100]),1),'| victim shove/step total %.0f, steps >1 voxel %d, shoved with NO contact (>0.05) %d'%(sum(J),sum(j>1 for j in J),NC))

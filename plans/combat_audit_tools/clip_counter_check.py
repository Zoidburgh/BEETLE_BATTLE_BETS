import sys,warnings; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
f=ns['_hit_spin']; I=18.4
for v in(5,10,20,30):
    J=.7*1.025*v; print(f'hit {v:2d} u/s, spin rad/s at lever 3/6/10/16:  now',[round(f(J*r,0,J,I,dict(P,HIT_SPIN=4.),False),1) for r in(3,6,10,16)],' old',[round(f(J*r,0,J,I,dict(P,HIT_SPIN=20.),False),1) for r in(3,6,10,16)])
# clip metrics vs truth: horn voxels sharing cells with the body, random overlapping poses
cs=ns['collision_stats']; rng=np.random.default_rng(3); D=[]
for _ in range(700):
    ns['physics_frame']+=100; ta,tv=rng.choice(list(TID),2); th=rng.uniform(-PI,PI); d=rng.uniform(8,28); off=rng.uniform(-9,9)
    v=mk(tv,0,0,rng.uniform(-PI,PI),6); a=mk(ta,-d*math.cos(th)-off*math.sin(th),-d*math.sin(th)+off*math.cos(th),th,5); a.horn_pitch=rng.uniform(0,.7)
    if rng.random()<.6: v.pitch,v.roll=rng.uniform(-.9,.9,2); v.y=rng.uniform(0,14)
    B=GEO[tv][0]; core=B[B[:,0]<3]; keep=GEO[tv]; GEO[tv]=(core,core[:1]); V={tuple(p) for p in vox(v)}; GEO[tv]=keep
    A=vox(a); real=sum(tuple(p) in V for p in A[((A-[a.x,0,a.z])@[math.cos(th),0,math.sin(th)])>4])
    old=False; cs['body_clip_steps']=0
    for q in ns['_pair_horn_segments'](a):
        x,y,z,t,_=ns['closest_point_on_segment'](v.x,v.y,v.z,*q[:6]); 
        old|=math.hypot(v.x-x,v.z-z)<5; ns['_note_body_clip'](a,v,q)
    D.append((real,old,cs['body_clip_steps']>0))
D=np.array(D); r=D[:,0]>=4
for n,c in(('old counter',1),('new counter',2)): k=D[:,c]>0; print(n,'fires',k.sum(),'| real clip (>=4 voxels in body):',(k&r).sum(),'| no voxel in the body at all:',(k&(D[:,0]==0)).sum(),'| misses',(~k&r).sum(),'of',r.sum())
i=src.index("    w(f\"  body_clip_steps:"); j=src.index("    _mss = collision_stats['min_shaft_shaft_dist']"); g=dict(ns); g['w']=print; exec('if 1:\n'+src[i:j],g)

import sys,warnings; warnings.filterwarnings('ignore'); exec(open(sys.argv[1]+'/sim.py').read())
# each calculated horn tip vs nearest DRAWN horn voxel, random poses
rng=np.random.default_rng(2)
for k in(0,1):
    P['HORN_FOLLOWS_TILT']=k
    for lo,hi in((0,.02),(.3,.6),(.8,1.4)):
        e=[]
        for t in TID:
            for i in range(60):
                ns['physics_frame']+=1; b=mk(t,rng.uniform(-3,3),rng.uniform(-3,3),rng.uniform(-PI,PI),5); b.y=20.; u=rng.uniform(-PI,PI); m=rng.uniform(lo,hi); b.pitch=m*math.cos(u); b.roll=m*math.sin(u); b.horn_pitch=rng.uniform(0,.6)
                V=vox(b)+frac(b); g=ns['_pair_horn_segments'](b)
                for q in g:
                    for f in(.3,.6,.85): e.append(np.sqrt(((V-(np.array(q[:3])*(1-f)+np.array(q[3:6])*f))**2).sum(1).min()))
        print(f'slider {k} body tilt {math.degrees(lo):.0f}-{math.degrees(hi):.0f} deg: calculated horn to nearest drawn voxel p50/90/max',np.round(np.percentile(e,[50,90,100]),1))

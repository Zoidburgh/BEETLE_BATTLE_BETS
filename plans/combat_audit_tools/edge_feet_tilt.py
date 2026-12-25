# Feet crossing the board edge: jumps of the ground tilt / rest height the feet read, old vs new. Straight runs, all arenas, all types.
import sys; sys.argv=['x','1','halfpipe']; exec(open('plans/combat_audit_tools/run_up_wall.py').read().split("ty={'rhino'")[0])
P=ns['physics_params']; IDS={'rhino':0,'stag':1,'hercules':2,'scorpion':3,'atlas':4,'bombardier':5,'spider':6,'giraffe':7}
D=lambda s:(math.degrees(math.atan(s[1])),-math.degrees(math.atan(s[2])))
print('jumps per 0.1 voxel moved, center on the board. hand-over = tilt target change when the center leaves the board')
for a in('halfpipe','crater','koth','dunes','ridge','saddle','funnel','tilt'):
    ns['floor_height_np']=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float); ns['TERRAIN_ON']=True
    out=[]
    for k in(0.,1.):
        P['EDGE_FEET']=k; rng=np.random.default_rng(4); J=[];H=[];X=[];W=[]
        for n in range(240):
            t=list(IDS)[n%8]; w=rng.uniform(0,6.28); q=rng.uniform(0,20); b=ns['Beetle'](q*math.cos(w),q*math.sin(w),rng.uniform(0,6.28),5); b.horn_type=t; b.horn_type_id=IDS[t]; p=None; d=b.rotation
            for s in range(500):
                b.x+=.1*math.cos(d); b.z+=.1*math.sin(d); b.y=5.; f=ns['terrain_support'](b)
                if f is None:
                    ft=ns['terrain_feet_tilt'](b)
                    if p and ft: e=(math.degrees(math.atan(ft[0])),-math.degrees(math.atan(ft[1]))); X.append(max(abs(e[0]-D(p)[0]),abs(e[1]-D(p)[1])))
                    break
                if p and b._ts_real<len(ns['_leg_strut_capsules'](b)) or (p and p[4]<len(ns['_leg_strut_capsules'](b))):
                    J.append(max(abs(D(f)[0]-D(p)[0]),abs(D(f)[1]-D(p)[1]))); H.append(abs(f[3]-p[3])); W.append(t)
                p=(*f,b._ts_real)
        J=np.array(J);H=np.array(H);X=np.array(X or [0]); bo=np.array([w=='bombardier' for w in W])
        out.append(f"tilt jumps >4: {(J>4).sum():4d} max {J.max():3.0f} (bombardier {(J[bo]>4).sum():3d}) rest height jumps >.5: {(H>.5).sum():4d} max {H.max():.1f} hand-over mean {X.mean():.0f} p90 {np.percentile(X,90):.0f}")
    print(f'{a:9s} old {out[0]}\n          new {out[1]}')

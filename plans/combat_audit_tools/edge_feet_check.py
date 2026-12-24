# Feet-plane fit: old (BP_SRC=old file) vs new, all terrain arenas, all types, float and float32 positions.
import sys; sys.argv=['x']; sys.path.insert(0,'plans/combat_audit_tools'); from h import *
sm=open('simulation.py',encoding='utf-8').read(); sn={'math':math,'np':np,'sys':sys,'os':os}
for n in ast.parse(sm).body:
    if isinstance(n,(ast.FunctionDef,ast.Assign)) and not getattr(n,'decorator_list',None):
        try: exec(compile(ast.Module([n],[]),'sim','exec'),sn)
        except Exception: pass
TS,TF=ns['terrain_support'],ns['terrain_feet_tilt']; tilt=lambda gx,gz:(math.degrees(math.atan(gx)),-math.degrees(math.atan(gz)))
for ty in(float,np.float32):
    for a in sn['TERRAIN_PROTOTYPES']:
        ns['floor_height_np']=sn['terrain_height_grid'](a); ns['floor_height_ext_np']=sn['terrain_height_grid'](a,extended=True); ns['TERRAIN_ON']=True
        rng=np.random.default_rng(3); J=[];J2=[];edge=0; g=ns['floor_height_np']; cells=np.argwhere(g>-500)
        for i in range(1500):
            c=cells[rng.integers(len(cells))]; x,z,r=c[0]-64+rng.random(),c[1]-64+rng.random(),rng.uniform(-3.1,3.1); t=['rhino','spider','scorpion','giraffe','bombardier'][i%5]; q=[];q2=[]
            for k in range(2):   # the same beetle, moved a hundredth of a voxel
                b=ns['Beetle'](ty(x+.01*k),ty(z),ty(r),5); b.horn_type=t; b.y=ty(5.); s=TS(b); q.append(None if s is None else tilt(s[1],s[2])); f=TF(b); q2.append(None if f is None else tilt(*f))
                if k==0 and s is not None and b._ts_real<len(ns['_leg_strut_capsules'](b)): edge+=1
            for Q,D in((q,J),(q2,J2)):
                if None not in Q: D.append(abs(Q[0][0]-Q[1][0])+abs(Q[0][1]-Q[1][1]))
        J=np.array(J);J2=np.array(J2); print(f'{ty.__name__:8s}{a:9s} at edge {edge:4d} | support: jumps>5deg {(J>5).sum():4d} max {J.max():6.1f} | edge-owned: jumps>5deg {(J2>5).sum():4d} max {J2.max():6.1f}')

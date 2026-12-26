# Do shots hit thin parts? The game's real check kernel. Usage: python shot_hits_check.py <source .py> <temp folder> (own cache, never the game's). Run from repo root.
import sys,ast,numpy as np
sys.path.insert(0,'.')
SRC,TMP=sys.argv[1],sys.argv[2]; sys.argv=['x','--fresh','--noseed','--cachedir',TMP+'/ticache_test']
import os,taichi as ti
import simulation
src=open(SRC,encoding='utf-8').read(); node=[n for n in ast.parse(src).body if isinstance(n,ast.FunctionDef) and n.name=='check_spray_hits_all'][0]
ns={'ti':ti,'simulation':simulation}
code='\n'.join(src.splitlines()[node.decorator_list[0].lineno-1:node.end_lineno]); open(TMP+'/kmod.py','w',encoding='utf-8').write('import taichi as ti, simulation\nspray_landed=ti.field(ti.i32,shape=simulation.MAX_SPRAY)\n'+code+'\n'); sys.path.insert(0,TMP); import kmod; ns['check_spray_hits_all']=kmod.check_spray_hits_all
own={}
@ti.kernel
def who(v:ti.i32)->ti.i32: return simulation.beetle_owner(v)
v1=next(v for v in range(1,400) if who(v)==1)
N=simulation.n_grid; pack=np.zeros((simulation.MAX_SPRAY,12),dtype=np.float32)
rng=np.random.default_rng(1)
def run(gap,thick,speed,life,own=0):
    simulation.voxel_type.fill(0)
    for g in range(thick):
        for y in range(30,40):
            for z in range(-6,7): simulation.voxel_type[N//2+gap+g,y,N//2+z]=v1
    n=300; hit=np.zeros(n,bool); simulation.num_spray[None]=n
    p=np.c_[rng.uniform(0,1,n),rng.uniform(33,36,n),rng.uniform(-4,4,n)]; L=life+rng.uniform(0,.3,n); full=np.zeros((simulation.MAX_SPRAY,3),np.float32); lf=np.zeros(simulation.MAX_SPRAY,np.float32)
    simulation.spray_active.fill(1); simulation.spray_owner.fill(own)
    for s in range(40):
        p[:,0]+=speed/60; L-=1/60; full[:n]=p; lf[:n]=L; simulation.spray_pos.from_numpy(full); simulation.spray_lifetime.from_numpy(lf)
        ns['check_spray_hits_all'](15,4,pack); hit|=(pack[:n,0].astype(int)&2)>0
    return 100*hit.mean()
for nm,sp,l in(('venom',42.,1.5),('bombardier',88.,.6)):
    print(nm,'| hits on a 1 voxel thin part: %3.0f%% point blank (1 voxel), %3.0f%% at 3, %3.0f%% at 12 | body 8 thick at 1: %3.0f%% | own shots on yourself %3.0f%%'%(run(1,1,sp,l),run(3,1,sp,l),run(12,1,sp,l),run(1,8,sp,l),run(1,8,sp,l,1)))

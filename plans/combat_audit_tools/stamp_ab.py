"""Beetle placing: blocks + bounds identical, time. python stamp_ab.py <old.py> <new.py>"""
import sys,os,ast,time,builtins,math; sys.path.insert(0,os.getcwd()); OLD,NEW=sys.argv[1:3]; sys.argv=['x']
import taichi as ti,numpy as np,simulation as D,renderer
class W:
    def __getattr__(s,k): return {'horn_shaft':12,'horn_prong':5,'back_body_height':6,'body_length':12,'body_width':7,'leg_length':8}.get(k.split('_',1)[1].replace('_value',''),0)
def load(SRC):
    t=ast.parse(open(SRC,encoding='utf-8').read()); G=dict(ti=ti,np=np,simulation=D,renderer=renderer,math=math,sys=sys,os=os,time=time,window=W()); DD={}; done=set()
    for n in t.body:
        if isinstance(n,(ast.FunctionDef,ast.ClassDef)): DD.setdefault(n.name,n)
        elif isinstance(n,ast.Assign):
            for g in n.targets:
                for q in ast.walk(g):
                    if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Store): DD.setdefault(q.id,n)
    def need(nm):
        if nm in done or nm in G or hasattr(builtins,nm) or nm not in DD: return
        done.add(nm); n=DD[nm]
        for q in ast.walk(n):
            if isinstance(q,ast.Name) and isinstance(q.ctx,ast.Load): need(q.id)
        exec(compile(ast.Module([n],[]),SRC,'exec'),G)
    for nm in ('place_beetle_kernels','rebuild_beetle','clear_beetles'): need(nm)
    import types; G['beetles']=[types.SimpleNamespace() for _ in range(4)]
    return G
A,B=load(OLD),load(NEW); T=[('rhino',0),('stag',1),('hercules',2),('scorpion',3),('bombardier',5),('spider',6),('giraffe',7)]; R=np.random.default_rng(4)
def a_run(k,v): A['place_beetle_kernels'][k](*v)
def b_run(k,v): B['place_beetle_kernels'][k](np.array(v,dtype=np.float32))
bad=noise=bb=n=0; ta=[];tb=[]
for name,hid in T:
    try:
        for G in (A,B):
            for k in range(4): G['rebuild_beetle'](k,12,5,4,6,12,7,8,name)
    except Exception as e:
        import traceback; traceback.print_exc(); print('skip',name,type(e).__name__,str(e)[:90]); continue
    for t in range(24):
        k=t%4; ids=[int(i) for i in D.PLAYER_VOXEL_IDS[k][:3]]; u=lambda a,b: float(R.uniform(a,b))
        v=[u(-40,40),u(0,15),u(-40,40),u(-3.1,3.1),u(-.6,.6),u(-.6,.6),u(-.4,.6),u(-.5,.5),u(-15,15),hid,u(-.2,.2),*ids,u(0,6.28),int(R.integers(2)),u(0,.4),12,6,int(R.integers(2)),int(R.integers(-1,2)),u(0,1),u(-1,1),[1e9,u(-10,10)][t%2],u(-.17,.17),u(-.5,.5)]
        o=[]
        for f,L in ((a_run,ta),(a_run,None),(b_run,tb)):
            D.voxel_type.fill(0); f(k,v); G=B if f is b_run else A
            o.append((D.voxel_type.to_numpy(),G['beetle_stamp_bounds'].to_numpy()[k]))
            if L is not None:
                q=[]
                for _ in range(7): t0=time.perf_counter(); f(k,v); q.append(time.perf_counter()-t0)
                L.append(np.median(q)*1000)
        n+=int((o[0][0]!=0).sum()); noise+=int((o[0][0]!=o[1][0]).sum()); bad+=int((o[0][0]!=o[2][0]).sum()); bb+=int((o[0][1]!=o[2][1]).sum())
print('blocks',n,'| old vs old',noise,'| old vs new',bad,'| bounds different',bb); print('ms per beetle: old %.3f new %.3f'%(np.median(ta),np.median(tb)))

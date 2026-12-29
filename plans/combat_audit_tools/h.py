"""Headless: run the REAL functions from beetle_physics.py (no edits, no taichi, no window)."""
import ast, sys, math, collections, time, random
import os
SRC=os.environ.get('BP_SRC','beetle_physics.py')
src=open(SRC,encoding='utf-8').read(); tree=ast.parse(src)
class Any:
    def __getattr__(s,k): return Any()
    def __call__(s,*a,**k): return Any()
    def __getitem__(s,k): return 0.0
    def __setitem__(s,k,v): pass
ns={'math':math,'time':time,'random':random,'deque':collections.deque,'sys':sys,'__file__':SRC,'os':__import__('os'),'json':__import__('json'),
    'BRACE_TRACE':False,'BALL_TRACE':False,'TERRAIN_ON':False,'physics_frame':1000}
import numpy as np; ns['np']=np
skipped=[]
def try_exec(n):
    try: exec(compile(ast.Module([n],[]),SRC,'exec'),ns); return True
    except Exception as e: skipped.append((n.lineno,type(e).__name__,str(e)[:60])); return False
for n in tree.body:
    if isinstance(n,(ast.FunctionDef,)):
        if n.decorator_list: continue
        try_exec(n)
    elif isinstance(n,ast.ClassDef) and n.name=='Beetle': try_exec(n)
    elif isinstance(n,ast.Assign):
        # literal / simple constants only: no calls except a safe few
        bad=[c for c in ast.walk(n) if isinstance(c,ast.Call) and not (isinstance(c.func,ast.Name) and c.func.id in('float','int','max','min','dict','set','list','range','deque','frozenset','abs') or isinstance(c.func,ast.Attribute) and isinstance(c.func.value,ast.Name) and c.func.value.id=='math')]
        if not bad: try_exec(n)
class _TI:
    round=staticmethod(lambda x:float(math.floor(abs(x)+0.5)*(1 if x>=0 else -1))); cos=math.cos; sin=math.sin; sqrt=math.sqrt; floor=math.floor
    f32='f32'; i32='i32'
ns['ti']=_TI
LOG=[]; TRACK={'pending_pitch','pending_roll','pending_yaw','pending_lift','angular_velocity','pitch_velocity','roll_velocity','x','y','z','vx','vz','vy'}
class TB(ns['Beetle']):
    on=False
    def __setattr__(s,k,v):
        if TB.on and k in TRACK:
            f=sys._getframe(1); LOG.append((s.__dict__.get('color'),k,f.f_lineno,v-s.__dict__.get(k,0.0)))
        s.__dict__[k]=v
class _Sim: BEETLE_BLUE=5; BEETLE_RED=6; BEETLE_P3=7; BEETLE_P4=8; n_grid=128
ns['simulation']=_Sim; ns['_COLOR_TO_SLOT']={5:0,6:1,7:2,8:3}
class _W: pass
for _c in('blue','red'):
    for _k,_v in dict(horn_shaft=12,horn_prong=5,back_body_height=6,body_length=12,body_width=7,leg_length=8).items(): setattr(_W,f'{_c}_{_k}_value',_v)
ns['window']=_W; ns.setdefault('_applied_remote_geo',{})
for _k,_v in dict(floor_height_np=np.zeros((128,128),np.float32),shrink_mask_np=np.zeros((128,128),np.uint8),bb_mask_np=np.zeros((128,128),np.uint8)).items(): ns.setdefault(_k,_v)   # endless-looking flat floor
try:   # the user's saved tuning (weights, speeds) over the code defaults, like the game does at boot
    for _r in __import__('json').load(open('beetle_tuning.json',encoding='utf-8')):
        for _t in ns['BEETLE_TYPE_STATS']:
            if _t['name']==_r.get('name'): _t.update({k:v for k,v in _r.items() if k in _t})
except OSError: pass
for _k,_v in dict(_EDGE_WAYS=np.array([(math.cos(q*math.pi/24),math.sin(q*math.pi/24)) for q in range(48)]),_FOOT_CELLS=np.array([.5,1.5,2.5]),_STEP_IN=np.linspace(1.,0.,9)).items(): ns.setdefault(_k,_v)   # (numpy constants the loader skips)

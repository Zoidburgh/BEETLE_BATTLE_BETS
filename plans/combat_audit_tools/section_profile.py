"""Every Taichi launch inside "tipping" and "hits", timed in a running match with bots.
python section_profile.py beetle_physics.py _probe69.py, run it with --canary 45 --bot-types a,b,c,d, read
_prof69.log, delete both. For another section move the _sec_69(...) anchors at the bottom."""
import sys
s=open(sys.argv[1],encoding='utf-8',newline='').read().replace('\r\n','\n')
def rep(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:70]); s=s.replace(a,b)
a='def save_perf_log():\n'; rep(a,a+'    return\n')
i=s.index("import taichi as ti"); i=s.index("\n",i)+1
s=s[:i]+'''
import time as _tm_69, collections as _co_69, atexit as _ae_69, taichi.lang.kernel_impl as _ki
class _KP: sec=None; k=_co_69.defaultdict(lambda:[0,0.0]); cur=None; steps=_co_69.defaultdict(list)
_orig_call_69=_ki.Kernel.__call__
def _new_call_69(self,*a,**q):
    if _KP.sec is None: return _orig_call_69(self,*a,**q)
    t=_tm_69.perf_counter(); r=_orig_call_69(self,*a,**q); d=(_tm_69.perf_counter()-t)*1000
    e=_KP.k[(_KP.sec,self.func.__name__)]; e[0]+=1; e[1]+=d; _KP.cur[self.func.__name__]=_KP.cur.get(self.func.__name__,0)+d
    return r
_ki.Kernel.__call__=_new_call_69
def _sec_69(n):
    t=_tm_69.perf_counter()
    if _KP.sec: _KP.steps[_KP.sec].append(((t-_KP.t0)*1000,_KP.cur))
    _KP.sec=n; _KP.cur={}; _KP.t0=t
def _dump_69():
    with open('_prof69.log','w') as f:
        for sec,L in _KP.steps.items():
            n=len(L); act=[x for x in L if x[0]>0.1]; L2=sorted(act,key=lambda x:-x[0]); top=L2[:max(1,len(L2)//20)]
            f.write(f"== {sec}: {n} steps, {len(act)} busy, busy avg {sum(x[0] for x in act)/max(1,len(act)):.3f} ms, p95 {top[-1][0]:.3f}, max {L2[0][0]:.3f}\\n")
            for (s2,k),(c,t) in sorted(_KP.k.items(),key=lambda z:-z[1][1]):
                if s2==sec: f.write(f"   {k:36s} {c:6d} calls {t/c:.3f} ms each, {t/max(1,len(act)):.3f} per busy step; in slowest 5%: {sum(x[1].get(k,0) for x in top)/len(top):.3f}\\n")
            f.write(f"   python etc in slowest 5%: {sum(x[0]-sum(x[1].values()) for x in top)/len(top):.3f}; overall {sum(x[0]-sum(x[1].values()) for x in act)/max(1,len(act)):.3f}\\n")
_ae_69.register(_dump_69)
'''+s[i:]
rep("        _t_fl2 = time.perf_counter()\n","        _t_fl2 = time.perf_counter()\n        _sec_69('tipping')\n")
rep("        _t_floor_end = time.perf_counter()\n","        _t_floor_end = time.perf_counter()\n        _sec_69(None)\n")
rep("                _t_resp_start = time.perf_counter()\n","                _t_resp_start = time.perf_counter()\n                _sec_69('hits')\n")
a="                _physics_timing['bc_response'] += (time.perf_counter() - _t_resp_start) * 1000\n"
rep(a,a+"                _sec_69(None)\n")
open(sys.argv[2],'wb').write(s.encode('utf-8'))

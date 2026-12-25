"""Which fields does Python touch that loading does not prepare (each first use = 10-30 ms freeze)?
python cold_fields_list.py <dir>/cands.json, then cold_fields.py <dir> beetle_physics.py [ev] writes
_probe75.py: run it with --canary 5 and read the @@ lines (ev = time real first events), then delete it."""
import sys,ast
S,src=sys.argv[1:3]; s=open(src,encoding='utf-8',newline='').read().replace('\r\n','\n'); L=s.split('\n')
main=max((n for n in ast.parse(s).body if isinstance(n,(ast.While,ast.Try,ast.With))),key=lambda n:n.end_lineno-n.lineno).lineno
code='''
import json as _j75, time as _t75
_R75=[]; _seen75=set()
for _n75,_o75,_w75 in _j75.load(open(r"%s/cands.json")):
    if (_n75,_o75) in _seen75: continue
    _seen75.add((_n75,_o75))
    try: _f75=eval(_n75)
    except Exception: continue
    if not isinstance(_f75, ti.Field): continue
    _i75=None if _f75.shape==() else (0,)*len(_f75.shape)
    try:
        if _o75=='Store': _v75=_f75[_i75]; _v75=_v75.to_numpy().tolist() if hasattr(_v75,'to_numpy') else _v75
        elif _o75 in('from_numpy','fill'): _v75=_f75.to_numpy()
        _a75=_t75.perf_counter()
        if _o75=='Load': _f75[_i75]
        elif _o75=='Store': _f75[_i75]=_v75
        elif _o75=='to_numpy': _f75.to_numpy()
        elif _o75=='from_numpy': _f75.from_numpy(_v75)
        else: _f75.fill(0)
        _R75.append(((_t75.perf_counter()-_a75)*1000,_n75,_o75,_w75))
        if _o75=='fill': _f75.from_numpy(_v75)
    except Exception as _e75: _R75.append((-1,_n75,_o75,repr(_e75)[:90]))
_c75=[r for r in _R75 if r[0]>6]
print(f"@@ tested {len(_R75)}, errors {sum(r[0]<0 for r in _R75)}, cold {len(_c75)}, total {sum(r[0] for r in _c75):.0f} ms")
for r in _c75: print(f"@@   {r[0]:.0f} ms {r[1]} {r[2]} {r[3]}")
def _case75(n,f):
    ti.sync(); a=_t75.perf_counter(); f(); ti.sync(); print(f"@@ {n}: {(_t75.perf_counter()-a)*1000:.0f} ms")
os._exit(0)
'''%S
if len(sys.argv)>3:  # real first events instead of the scan
    code='''
import time as _t75
def _case75(n,f):
    ti.sync(); a=_t75.perf_counter(); f(); ti.sync(); print(f"@@ {n}: {(_t75.perf_counter()-a)*1000:.0f} ms")
_case75('first giraffe, slot 0', lambda: rebuild_beetle(0,12,5,4,6,12,7,8,'giraffe'))
_case75('its neck position, first touch', lambda: _giraffe_pivot_local(beetles[0]))
_case75('first giraffe, slot 3', lambda: rebuild_beetle(3,12,5,4,6,12,7,8,'giraffe'))
star_mode=True; star_mode_active[None]=1; STAR_VARIANT='saddle'; queue_arena_switch('saddle')
_case75('first switch to saddle', lambda: update_pending_arena_switch(9.0))
STAR_VARIANT='lily'; queue_arena_switch('lily')
_case75('then lily pads', lambda: update_pending_arena_switch(9.0))
STAR_VARIANT='saddle'; queue_arena_switch('saddle')
_case75('saddle again', lambda: update_pending_arena_switch(9.0))
_case75('first match reset', reset_match)
_case75('second match reset', reset_match)
print('@@ floor cells', int((floor_height_np>-100).sum()))
os._exit(0)
'''
open('_probe75.py','wb').write(('\n'.join(L[:main-1])+'\n'+code).encode('utf-8'))

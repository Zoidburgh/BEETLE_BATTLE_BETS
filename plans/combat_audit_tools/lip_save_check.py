# THE CURVED LIP (lip_circle) against the same board flat to its edge: shoved outward at 10/s until the weight is d voxels past the flat part's end, then let go, pressing back.
# From how far out it still comes back (d), facing in / out / sideways (no key: stays on). `show <type> <face 0-2> <d> [flat]` = trace. CLAW=<grip>. Run from repo root.
import sys,os; A=sys.argv[1:]; sys.argv=['x','slope_test']; _s=open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read()
_w=open('plans/combat_audit_tools/wall_turn_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0]
_a="    if fy<-100 or not b._ts_ok: return False\n"; assert _a in _s; _s=_s.replace(_a,"    if fy<-100 or not b._ts_ok: return OFF(b,drive)\n")
_a="    sf=b._slope_follow_prev; hit="; assert _a in _s
_s=_s.replace(_a,"    b.no_floor_below=False\n"+_a).replace("    if fy<-100 or not b._ts_ok: return OFF","    cog=getattr(b,'_cog',None)\n    if cog is not None and not (b._ts_ok and cog>-100.): fy=cog\n    if fy<-100: return OFF")
_o=open; open=lambda p,*a,**k: __import__('io').StringIO(_s) if str(p).endswith('horn_turn_check.py') else _o(p,*a,**k)
exec(_w); open=_o
import json
for q in json.load(open('beetle_tuning.json')):
    for s in ns['BEETLE_TYPE_STATS']:
        if s['name']==q['name']: s['weight']=q['weight']
P['CLAW_GRIP']=float(os.environ.get('CLAW','.88')); P['EDGE_SYSTEM']=1.
def OFF(b,drive):
    b._walks=(drive*math.cos(b.rotation),drive*math.sin(b.rotation)) if drive else None
    b.no_floor_below=True; b.off=getattr(b,'off',0)+1; b.on_ground=False; b._deep_at=None; ns['_edge_fall'](b,DT); b.air_gap=0.; COG(b); return b.y>-6.
def COG(b): b._edge_seen=None; b._cog=ns['_edge_floor'](b) if ns['_edge_near'](b.x,b.z) else None
def go(t,face,v,flat=False,show=False):
    a=_S.ARENAS['lip_circle']; keep=dict(a)
    if flat: a.update(r=31.9,lip_slope=0.)
    sn['_EDGE_DIST'].clear(); load('lip_circle'); a.clear(); a.update(keep)
    yaw,drive=((math.pi,1.),(0.,-1.),(math.pi/2,0.))[face]
    b=mk(t,22.,0.,yaw); b.index=0; ns['beetles']=[b]; [step(b,t,0,0) for _ in range(12)]; far=0; let=None
    for s in range(300):
        w=b.x+float(((ns['_edge_look'](b) or {}).get('weight') or (b.x,))[0]-b.x)-31.9
        if let is None and w<v: b.vx=10.; b.vz=0.; b.slip_timer=.3; b.knockback_timer=.3; b.knockback_cap_hit=10.
        elif let is None: let=s
        ok=step(b,t,drive if let is not None else 0.,0); far=max(far,w)
        if ok and not b.no_floor_below: COG(b)
        if show and s%6==0: print('%.2f s weight %5.1f y %5.1f pitch %4.0f roll %4.0f v %5.1f vy %5.1f grip %.2f off %d'%(s/60,w,b.y,math.degrees(b.pitch),math.degrees(b.roll),b.vx,b.vy,ns['_claw_grip'](b),getattr(b,'off',0)))
        if not ok: return False,far
        if let is not None and s>let+30 and w<-3 and drive: return True,far
        if let is None and s>150: return False,far
    return (w<-1. if drive else b.y>-3),far
if __name__=='__main__':
    if A[:1]==['show']: print(go(A[1],int(A[2]),float(A[3]),A[-1]=='flat',True)); sys.exit()
    for face,nm in enumerate(('facing the board, forward','back to the board, backward','sideways, no key')):
        print('--',nm)
        for t in A or TY:
            o=[]
            for flat in(True,False):
                V=[v for v in (0,1,2,3,4,5,6,7,8,10) if go(t,face,float(v),flat)[0]]; o.append('%s'%(' '.join(map(str,V)) or 'none'))
            print('   %-9s flat edge: %-26s | lip: %s'%(t,o[0],o[1]))

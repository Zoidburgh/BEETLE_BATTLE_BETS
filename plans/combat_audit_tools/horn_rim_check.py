# HORN AGAINST A STEEP WALL AT THE OPEN EDGE of the board (slope_test, user 2026-12-29 screenshot): beetles stand / hang at the rim, push and turn into the wall.
# How deep does the drawn horn get, and is it with the middle ON the board or past it (the edge system's side)? args: types ; BP_SRC=<source> to compare
import sys; _W=sys.argv[1:]; sys.argv=['x','slope_test']
exec(open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read().split("if __name__")[0])
import inspect,re        # the step of horn_turn_check, but it goes on with the middle past the edge as long as something is over the board
_t=open('plans/combat_audit_tools/horn_turn_check.py',encoding='utf-8').read(); _t=_t[_t.index('def step('):]; _t=_t[:_t.index('    return True')+16]
_o="    if fy<-100 or not b._ts_ok: return False\n"; assert _o in _t; exec(_t.replace(_o,"    if not b._ts_ok: fy=b.y-1.\n    else: b.fall_ref=fy\n    if not b._ts_ok and b.y<ns['EDGE_RESUPPORT_MIN_Y']+min(getattr(b,'fall_ref',99.),ns['terrain_past_edge'](b.x,b.z)): return False      # (falls off)\n    if min(clear(b,G[t][0]),clear(b,G[t][1]))>90: return False\n").replace("sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.","sf=b._slope_follow_prev or (b.slope_pitch,b.slope_roll); hit=math.hypot(b.pitch-sf[0],b.roll-sf[1])"))
a='slope_test'; _S.CURRENT_ARENA=a; H=np.array(sn['terrain_height_grid'](a),float); ns['floor_height_np']=H; ns['floor_height_ext_np']=np.array(sn['terrain_height_grid'](a,extended=True),float); ns['terrain_feet_np']=np.array(sn['terrain_height_grid'](a,extended='feet'),float)
def depth(b,X):
    m=ns['_turns'](('y',b.rotation),('z',b.pitch),('x',b.roll)); w=X@m.T; d=0.
    for x,y,z in w:
        h=ns['_foot_ground_now'](b,b.x+x,b.z+z)
        if h>-500: d=max(d,h+.5-(b.y+y))
    return d
OUT={}
for t in _W or ['rhino','stag','hercules']:
    for r in range(150):
        rng=np.random.default_rng(r); on_x=rng.uniform(-2,27); z=rng.uniform(37,45); b=ns['Beetle'](on_x,z,rng.uniform(-3.1,3.1),5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; h=ns['terrain_past_edge'](b.x,b.z) if Sm(b.x,b.z)<-500 else Sm(b.x,b.z)
        b.y=float(h)+1.5; b.on_ground=True; b.active=True; dr=tn=0; hx=G[t][1]
        if depth(b,hx)>0: continue      # (starts in the wall)
        for s in range(120):
            if s%30==0: dr=rng.choice([1,1,0,-1]); tn=rng.choice([1,-1,1,-1,0])
            q=(b.x,b.z,b.rotation,b.pitch,b.roll)
            if not step(b,t,dr,tn): break
            if s<3: continue
            k='middle on the board' if getattr(b,'_ts_ok',False) else 'middle past the edge'; o=OUT.setdefault((t,k),[0,0,0,0.,0,None]); o[0]+=1
            if s%2: d=depth(b,hx); o[1]+=(d>1)*2; o[2]+=(d>2.5)*2; 
            else: d=0
            if d>o[3]: o[3]=d; o[5]=(r,s,round(b.x),round(b.z))
            o[4]+=abs(math.degrees(b.rotation-q[2]))>9 or math.hypot(b.x-q[0],b.z-q[1])>1.2 or math.degrees(math.hypot(b.pitch-q[3],b.roll-q[4]))>9
for (t,k),o in sorted(OUT.items()): print('%-9s %-21s %5d steps | horn in the wall >1: %.1f%% >2.5: %.1f%%, deepest %.1f at (try, step, x, z) %s | jerks %d'%(t,k,o[0],100*o[1]/o[0],100*o[2]/o[0],o[3],o[5],o[4]))

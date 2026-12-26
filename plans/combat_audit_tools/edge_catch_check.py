# EDGE YANK (user 2026-12-26). Run from repo root: python plans/combat_audit_tools/edge_catch_check.py
# runs the game's own floor block (cut out of the file) on a round board: the logged tipping poses, re-catch step by step
import sys,textwrap; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
t=src; i=t.index("        for slot in range(active_player_count):\n            if beetles[slot].active and not beetles[slot].is_falling and not hovering[slot]:\n                if slot in _lp_vals:"); j=t.index("        _t_fl = time.perf_counter()",i); FL=compile(textwrap.dedent(t[i:j]),'floor','exec')
i=t.index("                if (floor_y_by_slot[slot] > -100.0 and edge_lip_time[slot] > 0.0 and not edge_bridged[slot]"); j=t.index("                if floor_y_by_slot[slot] > -100.0 and _down_a_goal",i); LA=compile(textwrap.dedent(t[i:j]),'latch','exec')
X,Z=np.meshgrid(np.arange(128)-63.5,np.arange(128)-63.5,indexing='ij'); ns['floor_height_np']=np.where(np.hypot(X,Z)<=32,0.,-1000.)
class Z4(list): pass
ns.update(spawn_immunity=[0.]*4,shrink_radius=None,hole_mode=False,board_break_active=False,hovering=[False]*4,edge_bridged=[False]*4,geyser_save_t=[0.]*4,cog_floor_y=[0.]*4,active_player_count=1,TERRAIN_ON=False,CLIP_TRACE=False,_lp_clear={},_lp_air=0,physics_params=P)
rad=math.radians
for t_,rot,p,r,y,pv in(('rhino',190,64,1,1.78,17.),('rhino',160,131,64,4.4,4.),('hercules',105,24,9,3.,8.),('rhino',94,8,3,1.2,3.),('rhino',190,0,0,1.,0.)):
  for dist in(20,30,33):
    b=mk(t_,0,0,rad(rot),5); b.pitch,b.roll,b.y=rad(p),rad(r),y; v=ns['_placed_voxels'](b); lo=v[v[:,1].argmin()]; h=math.hypot(lo[0],lo[2]) or 1; b.x,b.z=lo[0]/h*dist,lo[2]/h*dist
    b._floor_reach=(.5,False,0.,0.); ns['beetles']=[b]; ns['edge_lip_time']=[.1]*4; ys=[]; c=0
    for s in range(12):
        low=float(ns['_posed_voxels'](b)[1][:,1].min())+int(b.y); ns.update(slot=0,floor_y_by_slot=[0.]*4,_lp_vals={0:low})
        exec(LA,ns)
        if ns['floor_y_by_slot'][0]<-100: ns['_lp_vals']={}; ns['_pole_low']=None
        exec(FL,ns); f=ns['floor_y_by_slot'][0]>-100; c+=f
        ns['edge_lip_time'][0]=0. if f else .1; ys.append(round(b.y,1))
    print(f"{t_:9} tilt {p}/{r} y {y} center at {dist}: caught {c}/12 steps, height {ys[:8]}",flush=True)

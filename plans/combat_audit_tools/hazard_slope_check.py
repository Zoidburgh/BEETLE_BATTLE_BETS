# HAZARDS ON THE SLOPED ARENAS, group by group: bomb lob, mine spots. Run from repo root: ... hazard_slope_check.py
import sys; sys.argv=['x','1','1']; exec(open('plans/combat_audit_tools/slope_fights_check.py',encoding='utf-8').read().split('def low(b):')[0])
A=[k for k,v in sn['ARENAS'].items() if isinstance(v,dict) and 'terrain' in v]
class _Ball: active=False; horn_type='ball'; x=y=z=0.; radius=5.
ns['bomb_ball']=_Ball(); ns['balls']=[]; ns['simulation'].arena_hazard_scale=staticmethod(lambda:1.0); ns['simulation'].HAZARD_REACH_LIVE=0; ns['simulation'].HAZARD_SCALE_LIVE=1.
ns['_is_net_host']=lambda:False; ns['shrink_radius']=None; ns['board_break_mode']=False; ns['hole_mode']=False
hf=ns['floor_height_np']
def top(x,z):
    H=ns['floor_height_np']; i,k=int(round(x+63.5)),int(round(z+63.5)); return float(H[i,k]) if 0<=i<128 and 0<=k<128 else -1000.
for a in ['flat']+A:
    board(a); ns['TERRAIN_ON']=a!='flat'; ns['bomb_landing_spots']=None; random.seed(4); rad=ns['_bomb_radius'](); G=ns['_ball_gravity'](ns['bomb_ball'],P); miss=[]; clear=99.; low_=[0,0]
    for _ in range(300):
        ns['begin_bomb_portal'](); x,y,z,vx,vy,vz=[ns['bomb_portal_'+k] for k in('x','y','z','vx','vy','vz')]; t=0.
        while t<6:
            t+=1/120; px,py,pz=x+vx*t,y+vy*t-G*t*t/2,z+vz*t; g=top(px,pz)
            if g>-500 and py-rad<=g: break
            if py<-20: break
        T=(vy+math.sqrt(vy*vy+2*G*max(0,y-rad-float(ns['_spawn_ground'](x,z)))))/G      # (only for scale)
        bx=[s for s in ns['bomb_landing_spots']]; miss.append(min(math.hypot(px-s[0],pz-s[1]) for s in bx) if py>-20 else 99)
    sp=ns['bomb_landing_spots']; ms=ns['_mine_spots'](sp)
    print('%-11s portal height %4.1f..  bomb lands off the good floor %3d of 300, worst %.1f | mine spots %4d of %4d'%(a,ns['bomb_portal_y'],sum(m>1.5 for m in miss),max(miss),len(ms),len(sp)))
for _n in tree.body:
    if isinstance(_n,ast.Assign) and getattr(_n.targets[0],'id','').startswith('_BB_'): exec(compile(ast.Module([_n],[]),'b','exec'),ns)
print('\nsaucer: how far over the highest ground under it, how high over the ground right below, height change per voxel it flies | geysers: floor height next to each')
YY,XX=np.meshgrid(xs,xs); 
for a in A:
    board(a); H=ns['floor_height_np']; ns['air_ground_np'],ns['ufo_lift_np']=ns['_smooth_grounds'](H,ns['floor_height_ext_np']); R0_=[]
    for _ in range(400):
        r,w=30*math.sqrt(random.random()),random.random()*6.283; x,z=r*math.cos(w),r*math.sin(w); u=ns['_ufo_y'](x,z); m=(np.hypot(XX-x,YY-z)<13)&(H>-500)
        if not m.any(): continue
        R0_.append((u-H[m].max(),u-(ns['_spawn_ground'](x,z)),abs(ns['_ufo_y'](x+1,z)-u),ns['_smooth_at'](ns['air_ground_np'],x,z)-ns['_spawn_ground'](x,z)))
    q=np.array(R0_); ns['geyser_mode']=True; ns['geyser_spots']=None; ns['geyser_epoch']=0; ns['hazard_seed']=5; ns['_is_net_guest']=lambda:False; sn['CURRENT_ARENA']=a; ns['simulation'].arena_fixed_geysers=staticmethod(lambda:[])
    ns['geyser_place'](); print('%-11s over the hill %4.1f..%4.1f | right below %4.1f..%4.1f | per voxel max %.2f | tornado foot off the ground by up to %.1f | geysers %s'%(a,q[:,0].min(),q[:,0].max(),q[:,1].min(),q[:,1].max(),q[:,2].max(),abs(q[:,3]).max(),[round(s[7],1) for s in ns['geyser_spots']]))

# HAZARDS ON THE SLOPED ARENAS, group by group: bomb lob, mine spots. Run from repo root: ... hazard_slope_check.py
import sys; sys.argv=['x','1','1']; exec(open('plans/combat_audit_tools/slope_fights_check.py',encoding='utf-8').read().split('def low(b):')[0])
A=[k for k,v in sn['ARENAS'].items() if isinstance(v,dict) and 'terrain' in v]
class _Ball: active=False; horn_type='ball'; x=y=z=0.; radius=5.
ns['bomb_ball']=_Ball(); ns['balls']=[]; ns['simulation'].arena_hazard_scale=staticmethod(lambda:1.0); ns['simulation'].HAZARD_REACH_LIVE=0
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

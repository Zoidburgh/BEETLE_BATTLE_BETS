# A beetle that is not walking meets the ground: thrown into a steep wall, dropped on even slopes, dropped / knocked along flat ground. GROUND_HITS 0 = old, 1 = new. Run from repo root.
import sys; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/wall_turn_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
g=P['GRAVITY']; HP=math.pi/2
def slope(m):
    X=np.arange(128)-63.5
    for n in('floor_height_np','floor_height_ext_np','terrain_feet_np'): ns[n]=np.repeat((m*X)[:,None],128,1)
def fly(b,v,vy=0.,up=0.,hit=.7): b.y+=up; b.on_ground=False; b.airborne_h=True; b.feet_off=True; b.air_gap=up; b.vz=v; b.vy=vy; b.knockback_timer=hit; b.knockback_cap_hit=v; b.air_carry=v
for w in(0.,1.):
    P['GROUND_HITS']=w; print('--','new' if w else 'old')
    for t in('rhino','scorpion'):
        o=[]
        for v in(12.,20.,30.,40.):
            load('slope_test'); b=mk(t,16.,-1.,0.); [step(b,t,0,0) for _ in range(20)]; y0=b.y; fly(b,v,6.,1.5); top=y0; off=0; e0=(v*v+36)/2/g+1.5; e=[]
            for s in range(120):
                if not step(b,t,0,0): break
                top=max(top,b.y); off=min(off,b.vz); e.append(b.air_gap)
            o.append('%2.0f/s: %4.1f up (can %.1f), back off %4.1f'%(v,top-y0,e0,-off))
        print(' wall %-9s'%t,' | '.join(o))
    for m in(0.,.18,.36,.84,1.73,2.4):
        slope(m); b=mk('rhino',10.,0.,HP); [step(b,'rhino',0,0) for _ in range(10)]; b.vx=b.vz=0.; fly(b,8.,0.,12.); x0=None; f=0; q=[]
        for s in range(110):
            f=min(f,b.vy)
            if not step(b,'rhino',0,0): break
            if x0 is None and b.air_gap<.05 and s>5: x0=b.x; f1=f
            if x0 is not None: q.append((-b.vx,b.vz,b.air_gap,x0-b.x))
        print(' drop on %2.0f deg | falls %3.0f/s | slides down %s | along %4.1f | went %4.1f in .5 s | off the ground again %.1f'%(math.degrees(math.atan(m)),-f1,' '.join('%.0f'%a[0] for a in q[:16:3]),q[0][1],q[min(29,len(q)-1)][3],max(a[2] for a in q)))

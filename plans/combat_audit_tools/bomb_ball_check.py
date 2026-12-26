# The bomb on the ball's new physics: launch lands where aimed, beetles / balls / shots against it next to a normal ball. Run from repo root.
import sys; sys.argv=['x','rhino','radius=5','rule=new']
src_=open('plans/combat_audit_tools/shot_ball_check.py',encoding='utf-8').read(); exec(src_[:src_.index('if __name__')])
def step(b,rad=5.):
    ns['_ball_fly'](b,DT,P); b.on_ground=b.y<=rad+.01
    if b.y<=rad: b.y=rad; ns['_ball_on_ground'](b,0.,1.,0.,P)
def one(bomb,x=0.,y=5.,z=0.,**k): b=ball(x,y,z,**k); b.radius=5.; b.is_bomb=bomb; P['BALL_WEIGHT']=.3; return b
if __name__=='__main__':
    # launch, solved like begin_bomb_portal
    for dist in(20.,45.,65.):
        b=one(True,0.,14.); g=ns['_ball_gravity'](b,P); vy=ns.get('BOMB_LAUNCH_VY',68.)*math.sqrt(g/(P['GRAVITY']*P['BALL_GRAVITY_MULTIPLIER'])); T=(vy+math.sqrt(vy*vy+2*g*9.))/g
        b.vx,b.vy=dist/T,vy; b.on_ground=False; top=0.; land=None
        for s in range(300):
            top=max(top,b.y); step(b)
            if land is None and b.on_ground: land=(s*DT,b.x)
        print('LAUNCH aimed %.0f: lands at %.1f after %.2f s (top %.0f), rolls on to %.1f'%(dist,land[1],land[0],top,b.x))
    for t in('rhino','hercules','stag'):
        for bomb in(False,True):
            a=beetle(t,-22.,0.,0.,5); b=one(bomb); ns['beetles']=[a]; ns['active_player_count']=1; st=ST[a.horn_type_id]; top=hop=0.; av=0.; touched=None
            for s in range(150):
                ns['physics_frame']+=1; a.save_previous_state(); b.save_previous_state()
                if touched is None or s<touched+20: a.apply_force(MF*st['accel']/st['weight'],0.,DT) if MF else None
                a.rotation+=a.angular_velocity*DT; a.update_physics(DT); floor(a); step(b); v0=a.vx
                if ns['ball_hit'](a,b,P) and touched is None: touched=s; av=a.vx-v0
                top=max(top,math.hypot(b.vx,b.vz)); hop=max(hop,b.y-5.)
            print('HIT %-8s walks into the %s: top speed %4.1f, hop %.1f, goes %5.1f, beetle slowed by %.1f'%(t,'BOMB' if bomb else 'ball',top,hop,b.x,-av))
    for nm,p,q,v in(('ball 40 into resting BOMB',False,True,40.),('BOMB 40 into resting ball',True,False,40.),('ball 40 into resting ball',False,False,40.)):
        a,b=one(p,-9.99,vx=v),one(q); w=lambda o:.6 if o.is_bomb else .3; m0=w(a)*a.vx; e0=w(a)*a.vx**2; ns['_balls_touch'](a,b,P)
        print('%-28s: %.1f / %.1f after | momentum %.2f -> %.2f, energy %.0f -> %.0f'%(nm,a.vx,b.vx,m0,w(a)*a.vx+w(b)*b.vx,e0,sum(w(o)*(o.vx**2+o.vy**2+o.vz**2) for o in(a,b))))
    _ball=ball
    for bomb in(False,True):
        def ball(*k,**kw): o=_ball(*k,**kw); o.is_bomb=bomb; return o
        for kind,n,nm in((0,20,'venom'),(1,50,'bombardier')): print('%s burst on the %s:'%(nm,'BOMB' if bomb else 'ball'),go(kind,n))

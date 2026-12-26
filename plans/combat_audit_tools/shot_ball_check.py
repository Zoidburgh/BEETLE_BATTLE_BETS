# Venom / bombardier on a ball: real drop flights through the game's own hit functions. BP_SRC=<source> to compare. Run from repo root.
import sys; sys.argv=['x','rhino','radius=5','rule=new']
src_=open('plans/combat_audit_tools/ball_grid.py',encoding='utf-8').read(); exec(src_[:src_.index('def depth(')])
class Off: active=False
ns['bomb_ball']=Off(); ns['mines']=[]; ns['mine_mode']=ns['chain_mine_mode']=False; ns['active_player_count']=0; ns['beetles']=[]
OFF=ns['RENDER_Y_OFFSET']; ns.setdefault('_splash_used',{}); ns['terrain_sample']=lambda x,z:0.
def go(kind,n,high=0.,side=0.,ground=None,weight=.3,rad=5,v0=(0.,0.,0.),steps=150,seed=1,far=14.,slope=None):
    P['BALL_WEIGHT']=weight; P['WEAPON_SPLASH']=.25; rng=np.random.default_rng(seed); b=ball(0.,rad+.0,0.,*v0); b.radius=rad; b.on_ground=True; ns['balls']=[b]; ns['_splash_used'].clear()
    sp=80. if kind else 42.; per=2 if kind else 3; left=n; D=[]; hits=0; top=jump=hop=spin=0.; was=(0.,0.,0.); early=0.
    col=(.2,.9,.2) if kind else (.9,.6,.2); fly=slope if slope is not None else (0. if kind else -11.)
    for s in range(steps):
        ns['physics_frame']+=1
        for _ in range(min(per,left)):
            t=far/sp; y=rad+high-(fly*t-7.5*t*t)
            if ground is not None: D.append([b.x-ground+rng.uniform(-1,1),.0,side+rng.uniform(-2,2),0.,0.,0.,2])
            else: D.append([b.x-far,y+rng.uniform(-1,1),b.z+side+rng.uniform(-2,2),sp,fly,0.,1])
        left-=min(per,left); pk=np.zeros((max(1,len(D)),12),np.float32)
        for i,d in enumerate(D):
            if d[6]==1:
                d[4]-=15*DT; d[0]+=d[3]*DT; d[1]+=d[4]*DT
                if d[1]<0.: d[1]=0.; d[4]=0.; d[3]*=.3; d[6]=2
            pk[i]=[1<<8,d[0],d[1]+OFF,d[2],d[3],d[4],d[5],*col,1.,d[6]]
        if D:
            fx=[]; ns['_spray_ball_and_mines_batched'](pk,fx); hits+=len(fx); h={int(f[7]) for f in fx}; ns['_spray_landings'](pk,0,fx); g={int(f[7]) for f in fx}; D=[d for i,d in enumerate(D) if i not in g and d[6]==1]
        v=(b.vx,b.vy,b.vz); jump=max(jump,math.dist(v,was)); top=max(top,math.hypot(b.vx,b.vz)); hop=max(hop,b.y-rad); spin=max(spin,math.dist(ns['_ball_spin'](b),(0,0,0)))
        ns['_ball_fly'](b,DT,P)
        b.on_ground=b.y<=rad+.01
        if b.y<=rad: b.y=rad; ns['_ball_on_ground'](b,0.,1.,0.,P)
        was=(b.vx,b.vy,b.vz)
    return 'hits %2d | top speed %4.1f, biggest jump %4.1f | after 2.5 s: %5.1f along %5.1f sideways | hop %4.1f | spin %4.1f'%(hits,top,jump,b.x,b.z,hop,spin)
if __name__=='__main__':
    for kind,nm,full in((0,'VENOM',20),(1,'BOMBARDIER',50)):
        print(nm)
        for lab,kw in(('3 drops',dict(n=3)),('8 drops',dict(n=8)),('full burst, middle',{}),('full, 3 to the side',dict(side=3.)),('full, high (top half)',dict(high=3.)),('full, low',dict(high=-3.)),('full, burst on the floor in front',dict(ground=6.)),('full, passes 7 to the side',dict(side=7.6)),('ball comes at you at 25',dict(v0=(-25.,0.,0.))),('ball runs away at 50',dict(v0=(50.,0.,0.),far=6.)),('heavy ball (1.0)',dict(weight=1.)),('light small ball (0.1, r 3)',dict(weight=.1,rad=3))):
            kw={'n':full,**kw}; print('  %-34s'%lab,go(kind,**kw))

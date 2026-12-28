# How much level speed the ball keeps at each bounce on the flat floor. BP_SRC=<source> to compare. Run from repo root.
exec(open('plans/combat_audit_tools/bomb_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
import numpy as np
P=N.get('physics_params') or P
def fly(vx,vy,secs=12.):
    b=ball_(0.,0.); b.vx,b.vy,b.vz=vx,vy,0.; b.on_ground=False
    N['_set_ball_spin'](b,np.zeros(3))
    L=[]; 
    for i in range(int(secs*60)):
        N['physics_frame']+=1; N['_ball_fly'](b,1/60,P)
        if b.y<=5.:
            b.y=5.; h=b.vx; c=N['_ball_on_ground'](b,0.,1.,0.,P)
            if c>7.5: L.append('%.0f>%.0f'%(h,b.vx))
        if abs(b.vx)<.05 and b.y<5.05 and abs(b.vy)<3: break
    return 'level speed at each bounce %s | total %.0f voxels, %.1f s'%(' '.join(L[:8]),b.x,i/60)
print({k:P.get(k) for k in('BALL_ROLL_DRAG','BALL_HIT_BOUNCE','BALL_HIT_GRIP','GRAVITY')})
for v in((40.,50.),(50.,35.),(25.,60.),(40.,0.)): print('start level %d up %d:'%v,fly(*v))

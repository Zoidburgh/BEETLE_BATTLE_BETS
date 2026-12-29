# Claw grip on slopes, 0 = off vs on: standing (all types), walking up / down / across, a hit down the slope, shaking at standstill. Run from repo root.
import sys,os; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test'); S_=ns['BEETLE_TYPE_STATS']; D=json.load(open('beetle_tuning.json')) if 'json' in globals() else __import__('json').load(open('beetle_tuning.json'))
for q in D:
    for s in S_:
        if s['name']==q['name']: s['weight']=q['weight']
AN=(.18,.36,.53,.7,.9,1.2,1.73,2.4)
def go(t,m,yaw,drive,n=90,hit=None):
    slope(m); b=mk(t,25.,0.,yaw); [step(b,t,0,0) for _ in range(12)]; b.vx=b.vz=0.; x0,z0=b.x,b.z; tw=0; pv=0; dn=0
    if hit: b.vx=-hit; b.knockback_timer=.7; b.knockback_cap_hit=hit; b.slip_timer=.7; b.slip_left=0.; b.knock_dir=(-1.,0.); b.air_carry=hit
    for s in range(n):
        if not step(b,t,drive,0): break
        d=b.vx-pv; tw+=abs(d) if s>30 else 0; pv=b.vx; dn+=b.air_gap>.3
    return x0-b.x,b.z-z0,-b.vx,tw,dn
for t in TY:
    w=[s['weight'] for s in S_ if s['name']==t][0]
    for g in(0.,.8):
        P['CLAW_GRIP']=g; print('%-9s weight %.2f grip %.1f | '%(t,w,g)+' | '.join('%2.0f deg: stands %3.0f, up %4.0f, down %4.0f, across %3.0f, hit 15: %3.0f'%(math.degrees(math.atan(m)),go(t,m,HP,0)[0],-go(t,m,0.,1)[0],go(t,m,math.pi,1)[0],go(t,m,HP,1)[0],go(t,m,HP,0,90,15.)[0]) for m in(.36,.9,2.4)))
    P['CLAW_GRIP']=.8; print('          stands still up to: '+' '.join('%2.0f:%.1f'%(math.degrees(math.atan(m)),go(t,m,HP,0)[0]) for m in AN),'| shake',max(round(go(t,m,HP,dr)[3],1) for m in AN for dr in(0,)))
o=[]
for g in(0.,.8): P['CLAW_GRIP']=g; o.append([go(t,0.,.7,d)[:3] for t in TY for d in(0,1,-1)])
print('flat ground the same:',np.abs(np.array(o[0])-np.array(o[1])).max()<1e-4)
load('slope_test')
for g in(0.,.8): P['CLAW_GRIP']=g; print('climbing the wall, highest y, grip',g,':',' '.join('%s %s'%(t,'/'.join('%.1f'%climb(t,16.,2.,math.pi/2-a)[0] for a in(0.,.5,-.8))) for t in TY))

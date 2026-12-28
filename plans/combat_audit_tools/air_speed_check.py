# A beetle thrown up and back by a hit, flat floor: level speed on the way, how high, how far. BP_SRC=<source> to compare. Run from repo root.
exec(open('plans/combat_audit_tools/bomb_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
def fly(t,level,up,high=0.):
    d=dict(top=0.,air=0,L=[])
    def mkb():
        b=beetle(t,0.,0.,0.)
        if high: b.y+=high; b.airborne_h=True; b.on_ground=False; b.air_gap=high
        return b
    def step(k,b):
        if k==2:
            b.vx=-level; b.knockback_timer=.7; b.knockback_cap_hit=level; b.slip_timer=.7; b.knock_dir=(-1.,0.); N['_hit_throw_up'](b,up)
        d['top']=max(d['top'],b.y); d['air']+=bool(b.airborne_h)
        if k%12==2: d['L'].append('%.0f'%math.hypot(b.vx,b.vz))
        return []
    o=run(WHAT,3.,mkb,step); return 'high %4.1f air %.2f s moved %5.1f | speed every 0.2 s: %s'%(d['top']-1,d['air']/60,o['moved'],' '.join(d['L'][:12]))
if __name__=='__main__':
    for lab,a in (('hop, 20 back 15 up',(20.,15.)),('30 back 30 up',(30.,30.)),('40 back 45 up',(40.,45.)),('30 back 30 up, from 25 high',(30.,30.,25.))): print('%-28s'%lab,fly('rhino',*a))

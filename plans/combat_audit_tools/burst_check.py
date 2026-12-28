# EXPLOSION (air_burst) at every spot around a beetle / ball, on the ground and in the air. A few seconds. Run from repo root. PUFF='(24.,140.)' WHOM='rhino ball'
import sys,os,statistics as st
s=open('plans/combat_audit_tools/hazard_check.py').read(); i=s.index("if WHAT=='sandstorm':"); sys.argv=['x','comet','rhino']; exec(s[:i])
N['_floor_there']=lambda x,z,immune=False: np.ones(len(x),bool)
for kv in os.environ.get('SET','').split(';'):
    if kv: k,v=kv.split('='); N[k]=eval(v)
SZ=eval(os.environ.get('PUFF','(24.,140.)'))
def go(t,p,h=0.,ang=None):
    def mkb():
        b=ball_(0.,0.,t=='bomb') if t in('ball','bomb') else beetle(t,0.,0.,0.)
        if h: b.y+=h; b.airborne_h=True; b.on_ground=False; b.air_gap=h
        return b
    d={}
    def step(k,b):
        if k==2: N['air_burst'](p[0],p[1],p[2],*SZ,'comet')
        if k==14: d['v']=(b.vx,b.vy,b.vz); d['w']=(b.pitch_velocity,b.roll_velocity)
        d['min']=min(d.get('min',0),b.vy)
        return []
    o=run(WHAT,2.2,mkb,step); o['v']=d['v']; o['low']=d['min']; return o
CASES=[('middle of the back',(0,9,0)),('back, a bit left',(0,9,-3)),('on the rear',(-8,8,0)),('on the head',(8,8,0)),('horn tip',(17,13,0)),('side, body high',(0,5,-9)),('side, at the legs',(0,1.5,-9)),('side, floor by the leg',(0,.5,-7)),('behind, low',(-13,2,0)),('in front, low',(16,2,0)),('under the belly',(0,.5,0)),('under one side',(0,.5,-4)),('floor 10 off',(0,.5,-12)),('floor 15 off',(0,.5,-16)),('air 6 above',(0,14,0)),('air, up left',(0,12,-9))]
AIR=[('in air: hit from above',(0,18,0)),('in air: from below',(0,4,0)),('in air: from the side',(0,11,-9))]
if __name__=='__main__':
    for t in os.environ.get('WHOM','rhino hercules').split():
        print('##',t); M=[]
        for lab,p in CASES+[(a,b) for a,b in AIR]:
            o=go(t,p,10. if lab.startswith('in air') else 0.); M.append(o['moved'])
            print('  %-24s speed %5.1f,%5.1f,%5.1f | moved %5.1f high %4.1f tilt %5.1f turned %5.0f | step %.0f'%(lab,*o['v'],o['moved'],o['high'],o['tilt'],o['turn'],o['jump']),flush=True)
        print('  median %.1f max %.1f'%(st.median(M),max(M)))

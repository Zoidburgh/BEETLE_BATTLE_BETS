# THE TORNADO RIDE, all types, many starts: sucked in, up, round, out? How tilted, how high, how far, how alike from start to start. Run from repo root: ... tornado_ride_check.py [variant file]
import sys; _V=sys.argv[1:]; sys.argv=['x','none']; exec(open('plans/combat_audit_tools/hazard_check.py',encoding='utf-8').read().split("if WHAT=='sandstorm':")[0]); ns_=N
def ride(t,d,ang,face,mv):
    st=dict(tx=0.,tz=0.); r=dict(tilt=0.,high=0.,near=99.,up=None,out=None,rounds=0.,turn=0.); la=[None]; b0=[None]
    def step(k,b):
        x,z=mv*(k*DT-1.),0.; st.update(tx=x,tz=z); N['tornado_air'](x,z,DT,P)
        q=math.hypot(b.x-x,b.z-z); r['near']=min(r['near'],q); a=math.atan2(b.z-z,b.x-x)
        if la[0] is not None and q>1. and q<18: r['rounds']+=((a-la[0]+math.pi)%(2*math.pi)-math.pi)/(2*math.pi)
        la[0]=a; r['high']=max(r['high'],b.air_gap)
        if b.horn_type!='ball': r['tilt']=max(r['tilt'],math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))))
        if r['up'] is None and b.air_gap>8.: r['up']=k*DT
        if 'high18' not in r and b.air_gap>18.: r['high18']=k*DT
        if r['up'] is not None and r['out'] is None and q>18.: r['out']=k*DT; r['oh']=b.air_gap; r['ov']=math.hypot(b.vx,b.vz); r['drift']=k*DT-r.get('high18',k*DT); r['t_out']=r['tilt']
        if r['out'] and 'land' not in r and b.air_gap<.6: r['land']=math.hypot(b.x-x,b.z-z)
        b0[0]=b; return []
    x,z=d*math.cos(ang)-mv,d*math.sin(ang); m=(lambda:ball_(x,z)) if t=='ball' else (lambda:beetle(t,x,z,face)); o=run('none',7.,m,step); r['turn']=abs(o['turn']); r['back']=0. if t=='ball' else math.cos(b0[0].pitch)*math.cos(b0[0].roll)<0.; return r
def table(lab):
    print('==',lab); every=[]
    for t in TYPES+['ball']:
        R=[ride(t,d,a,a*2.3+d,mv) for d in (4.,9.,14.) for a in (0.,1.6,3.1,4.7) for mv in (0.,12.)]; every+=R; g=lambda k:np.array([q[k] for q in R if q.get(k) is not None],float); f=lambda k:'%4.1f (%4.1f-%4.1f)'%(np.median(g(k)),*np.percentile(g(k),[10,90])) if len(g(k)) else '  -  '
        print('%-10s taken up %2d of %d, let out %2d | off the ground after %s | ride %s, of it over 18 high %s | top %s | tilt %s | rounds %s, body turned %s | out at %s, speed %s, lands %s'%(t,len(g('up')),len(R),len(g('out')),f('up'),'%4.2f'%np.median([q['out']-q['up'] for q in R if q['out']]) if len(g('out')) else '-',f('drift'),f('high'),f('tilt'),f('rounds'),f('turn'),f('oh') if len(g('out')) else '-',f('ov') if len(g('out')) else '-',f('land')),flush=True)
if __name__=='__main__':
    N.setdefault('air_ground_np',None); _V or table('as it is')
    for v in _V: exec(open(v).read(),N); table(v[-20:])

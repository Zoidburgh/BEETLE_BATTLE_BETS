# DOES THE TORNADO KEEP SOMEONE? 8 s rides on the game's own path (and standing still), starts from the very middle out, player pushing or not:
# how long in the air inside it, how long upside down (tilt > 100). Run from repo root: ... tornado_stuck_check.py [types] [trace]
import sys; A=[a for a in sys.argv[1:] if a!='trace']; TR='trace' in sys.argv; sys.argv=['x','none']; exec(open('plans/combat_audit_tools/hazard_check.py',encoding='utf-8').read().split("if WHAT=='sandstorm':")[0])
N.setdefault('air_ground_np',None)
def path(p): x=36*math.sin(p)+10*math.sin(2.3*p+1.7)+4*math.sin(5.1*p); z=36*math.cos(.7*p)+10*math.cos(1.9*p+.8)+4*math.cos(4.3*p); q=max(1.,math.hypot(x,z)/36); return x/q,z/q
def ride(t,d,ang,p0,sp,push):
    r=dict(inside=0.,flip=0.,mid=0.,tilt=0.); log=[]; x0,z0=path(p0)
    def step(k,b):
        x,z=path(p0+k*DT*.18*sp); N['tornado_air'](x,z,DT,P); q=math.hypot(b.x-x,b.z-z); u=math.cos(b.pitch)*math.cos(b.roll); tl=math.degrees(math.acos(max(-1,min(1,u))))
        if b.air_gap>4 and q<18: r['inside']+=DT; r['mid']+=DT*(q<6); r['flip']+=DT*(tl>100)
        r['tilt']=max(r['tilt'],tl)
        if k%12==0: log.append('%.1fs d%.0f h%.0f tilt%.0f p%.0f r%.0f v%.0f'%(k*DT,q,b.air_gap,tl,math.degrees(b.pitch),math.degrees(b.roll),b.vy))
        return []
    run('none',8.,(lambda:ball_(x0+d*math.cos(ang),z0+d*math.sin(ang))) if t=='ball' else (lambda:beetle(t,x0+d*math.cos(ang),z0+d*math.sin(ang),ang*2.3+d)),step,walk=push); r['log']=log; return r
W=None
for t in A or TYPES+['ball']:
    R=[(ride(t,d,a,p,s,w),(d,a,p,s,w)) for d in (.5,3.,8.,14.) for a in (.3,2.4,4.5) for p in (.4,3.1) for s in (0.,1.) for w in ((None,1.) if t!='ball' else (None,))]
    g=lambda k:np.array([q[k] for q,_ in R]); print('%-10s inside median %.1f, 90%% %.1f, worst %.1f s (over 3 s: %d of %d) | near the middle worst %.1f | upside down %d rides, worst %.1f s | tilt median %.0f, 90%% %.0f'%(t,np.median(g('inside')),np.percentile(g('inside'),90),g('inside').max(),(g('inside')>3).sum(),len(R),g('mid').max(),(g('flip')>.1).sum(),g('flip').max(),np.median(g('tilt')),np.percentile(g('tilt'),90)),flush=True)
    if TR:
        for key in ('inside','flip'): q,c=max(R,key=lambda s:s[0][key]); print(key,'worst, start',c); print('\n'.join(q['log'][:32]))

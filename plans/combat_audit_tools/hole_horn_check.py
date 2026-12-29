# RHINO (or <type>) WITH A LOW HORN charging over the narrow ends of the yin-yang holes (lip_yinyang): how fast does it shoot up, how high, biggest turn in one step?
# TY1=<type> N=<traces of the worst>, BP_SRC=<source> for before / after. Run from repo root.
# rhino, horn low, charging through the narrow ends of the yin-yang holes. SHOW=<n> traces the n-th worst
import sys; sys.argv=['x']
exec(open('plans/combat_audit_tools/lip_save_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
P['CLAW_GRIP']=1.32; D=math.degrees
load('lip_yinyang'); HM=ns['floor_height_np']
htc=ns['horn_terrain_contact']
def run(x,z,yaw,show=False,t='rhino',hp=-.087,n=110,sp=18.):
    if HM[int(x+64),int(z+64)]<-100: return None
    b=mk(t,x,z,yaw); b.index=0; b.horn_pitch=hp; ns['beetles']=[b]; [step(b,t,0,0) for _ in range(8)]; COG(b)
    b.vx,b.vz=sp*math.cos(yaw),sp*math.sin(yaw); up=0;at=0;off=0; pv=0
    for s in range(n):
        y0,p0,r0,x0,z0=b.y,b.pitch,b.roll,b.x,b.z
        b.forward_bonus=.5; ok=step(b,t,1,0)
        if ok and not b.no_floor_below: COG(b)
        d=b.y-y0; dt_=D(math.hypot(b.pitch-p0,b.roll-r0)); off+=b.no_floor_below
        g=ns['terrain_past_edge'](b.x,b.z); h=b.y-g
        if h>up: up=h; at=s
        if show and s%2==0:
            rr=getattr(b,'_rear_off',(0,0)); print('%3d x %6.1f z %6.1f y %5.1f over ground %4.1f vy %5.1f v %5.1f tilt %4.0f %4.0f rear %3.0f %3.0f %s gap %.1f'%(s,b.x,b.z,b.y,h,b.vy,math.hypot(b.vx,b.vz),D(b.pitch),D(b.roll),D(rr[0]),D(rr[1]),'VOID' if b.no_floor_below else '',b.air_gap))
        if not ok: return up,at,off,'gone',D(b.pitch)
    return up,at,off,'ok',D(b.pitch)
def wrap(nm):
    f=ns[nm]
    def g(b,*a,**k):
        q=(b.y,b.x,b.z,b.pitch,b.roll); r=f(b,*a,**k); L.append('%s%s dy %.1f dx %.1f rear %s'%(nm,'(void)' if k.get('past_edge') else '',b.y-q[0],math.hypot(b.x-q[1],b.z-q[2]),'%.0f %.0f'%tuple(D(v) for v in getattr(b,'_rear_off',(0,0))))); return r
    ns[nm]=g
for n in ('horn_terrain_contact','_edge_fall','_meets_ground','_edge_clear'): wrap(n)
ts=ns['terrain_support']
def ts2(b,*a,**k): r=ts(b,*a,**k); L.append('support %s'%(None if r is None else ' '.join('%.1f'%v for v in r))); return r
ns['terrain_support']=ts2
def go2(x,z,yaw,t='rhino',hp=-.087,sp=18.,n=110):
    global L
    if HM[int(x+64),int(z+64)]<-100: return None
    L=[]; b=mk(t,x,z,yaw); b.index=0; b.horn_pitch=hp; ns['beetles']=[b]; [step(b,t,0,0) for _ in range(8)]; COG(b); b.vx,b.vz=sp*math.cos(yaw),sp*math.sin(yaw); R=[]
    for s in range(n):
        L=[]; y=b.y; p,r=b.pitch,b.roll; b.forward_bonus=.5; ok=step(b,t,1,0)
        if ok and not b.no_floor_below: COG(b)
        n_=b._lean_now
        R.append((b.y,b.y-y,D(math.hypot(b.pitch-p,b.roll-r)),b.vy,'%d x %.1f z %.1f y %.1f (%+.1f) vy %.1f tilt %.0f %.0f slope %.0f %.0f src %s lean %s cog %s %s| %s'%(s,b.x,b.z,b.y,b.y-y,b.vy,D(b.pitch),D(b.roll),D(b.slope_pitch),D(b.slope_roll),getattr(b,'_slope_follow_src',0),n_ and '%.0f %.0f > %.0f %.0f'%(D(n_[0]),-D(n_[1]),D(n_[4]),-D(n_[5])),getattr(b,'_cog',None),'VOID ' if b.no_floor_below else '',' ; '.join(L))))
        if not ok: break
    Y=np.array([q[0] for q in R]); k=max(range(len(Y)),key=lambda i:Y[i]-Y[max(0,i-6)]); return Y[k]-Y[max(0,k-6)],k,Y.max()-4.8,max(q[2] for q in R),R
if __name__=='__main__':
    o=[]
    for yaw in (2.42,2.1,2.8,.7,-.7,-2.4):
        for cx,cz in ((-31.,3.),(-33.,2.),(-29.,6.),(31.,-3.),(29.,-6.)):
            r=go2(cx-18*math.cos(yaw),cz-18*math.sin(yaw),yaw,os.environ.get("TY1","rhino"))
            if r: o.append((r,cx,cz,yaw))
    o.sort(key=lambda q:-q[0][0]); print('SUM rise>2.5 in .1 s: %d of %d | mean rise %.1f | highest over board mean %.1f max %.1f | biggest turn in a step: mean %.0f max %.0f'%(sum(q[0][0]>2.5 for q in o),len(o),np.mean([q[0][0] for q in o]),np.mean([q[0][2] for q in o]),max(q[0][2] for q in o),np.mean([q[0][3] for q in o]),max(q[0][3] for q in o)))
    for q in o[:int(os.environ.get('N','3'))]:
        r=q[0]; print('--- rise %.1f, over board %.1f, turn %.0f'%(r[0],r[2],r[3]),q[1:]); [print(a[4]) for a in r[4][max(0,r[1]-9):r[1]+2]]

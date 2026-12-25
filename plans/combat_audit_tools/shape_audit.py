"""SHAPE AUDIT: every beetle type, the physics horn lines + body + legs vs the DRAWN voxels
(same steps as place_animated_beetle), over sizes and horn angles, body flat and facing +x.
Run: python plans/combat_audit_tools/shape_audit.py [detail type]"""
import os,sys,warnings; warnings.filterwarnings('ignore')
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'h.py')).read())
import itertools
NAMES=[s['name'] for s in ns['BEETLE_TYPE_STATS']]
ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4
PIV=[3.,5.]; ns['_giraffe_pivot_local']=lambda b:(float(PIV[0]),float(PIV[1]))
rnd=lambda a:np.sign(a)*np.floor(np.abs(a)+.5)
DEFP={'scorpion':ns.get('HORN_DEFAULT_PITCH_SCORPION',0.)}
MODE=float(os.environ.get('REAL','2')); ns.setdefault('physics_params',{})['REAL_SHAPES']=MODE
def geo(t,sh,pr,**k):
    g=ns['generate_beetle_geometry'](sh,pr,horn_type=t,**k)
    if t=='giraffe':
        PIV[:]=ns['generate_beetle_geometry']._giraffe_pivot
    legs=np.array([v[:3] for part in(g[1],g[2]) for l in part for v in l],float)
    tips=[np.array([v[:3] for v in l],float) for l in g[2]]
    return np.array([v[:3] for v in g[0]],float),legs,tips
def pose(t,B,hp,hy,tail=0.,bl=12,bb=6):
    """drawn body voxels in beetle space, plus which of them are moving-horn / fixed-horn"""
    X=B.copy(); px,py=(2.,2.) if t=='scorpion' else (3.,2.)
    if t=='giraffe': px,py=PIV[0],float(int(PIV[1]))
    x,y,z=B.T
    m={'scorpion':(x>=2)&(abs(z)>2),'atlas':(x>=3)&(abs(z)<=1.5),'spider':x>99,'giraffe':x>int(px)}.get(t,x>=3)
    rx,ry,rz=x[m]-px,y[m]-py,z[m]; c,s,cy,sy=math.cos(hp),math.sin(hp),math.cos(hy),math.sin(hy)
    if t=='giraffe':
        tx,tz=rx*cy-rz*sy,rx*sy+rz*cy; X[m,0]=tx*c-ry*s+px; X[m,1]=rnd(tx*s+ry*c+py); X[m,2]=tz
    else:
        turn=np.ones(len(rx),bool)
        if t=='hercules': turn=(y[m]<5)|((y[m]<8)&(rx>=10))
        if t=='scorpion':
            d=DEFP['scorpion']; a=np.where(rz<-1,d-(hp-d),hp); qx,qy=rx*np.cos(a)-ry*np.sin(a),rx*np.sin(a)+ry*np.cos(a)
        else: qx=np.where(turn,rx*c-ry*s,rx); qy=np.where(turn,rx*s+ry*c,ry)
        if t=='stag':
            S=np.where(rz<-.1,1.,np.where(rz>.1,-1.,0.)); C=np.where(S==0,1.,cy); wx,wz,wy=qx*C+rz*S*sy,-qx*S*sy+rz*C,qy
        elif t=='hercules': wx,wy,wz=qx,qy*cy-rz*sy,qy*sy+rz*cy
        else: wx,wz,wy=qx*cy+rz*sy,-qx*sy+rz*cy,qy
        X[m,0],X[m,1],X[m,2]=wx+px,rnd(wy+py),wz
    if t=='scorpion':
        tl=(x>=-bl)&(x<=-bl+30)&(y>=bb+3)&(abs(z)<=1.5); a=math.radians(15.+tail); r0,r1=X[tl,0]+bl-1,X[tl,1]-bb
        X[tl,0]=r0*math.cos(a)-r1*math.sin(a)-bl+1; X[tl,1]=rnd(r0*math.sin(a)+r1*math.cos(a)+bb)
    return X,m
def dseg(P,s):
    a,b=np.array(s[:3]),np.array(s[3:6]); d=b-a; L=d@d; f=np.clip((P-a)@d/L,0,1) if L>0 else np.zeros(len(P)); return np.sqrt(((P-a-f[:,None]*d)**2).sum(1)),f
def beetle(t,sh,pr,hp,hy,tail=0.):
    b=ns['Beetle'](0,0,0.,5); b.horn_type=t; b.horn_type_id=NAMES.index(t); b.y=0.; b.horn_pitch=hp; b.horn_yaw=hy; b.horn_shaft_len=sh; b.horn_prong_len=pr; b.tail_rotation_angle=tail; b.rotation=0.
    ns['physics_frame']+=1; return b
def hornvox(t,B,X,m):
    x,y,z=B.T
    if t=='scorpion': return m|((abs(z)<=1.5)&(y>=9))
    if t=='bombardier': return x>=3
    if t=='spider': return x>=3
    return x>=3
def measure(t,sh,pr,hp,hy):
    B,_,_=geo(t,sh,pr); X,m=pose(t,B,hp,hy); H=X[hornvox(t,B,X,m)]
    S=ns['horn_collision_segments'](beetle(t,sh,pr,hp,hy)); out=[]
    for s in S:
        s=np.array(s[:6]); F=np.linspace(0,1,21)[:,None]; P=s[:3]*(1-F)+s[3:]*F; D=np.sqrt(((P[:,None]-X[None])**2).sum(2)).min(1)
        out.append((D[-1],D.max(),D.mean()))
    miss=np.min([dseg(H,s)[0] for s in S],0)
    return S,out,miss,H
if __name__=='__main__':
    print('EMPTY = how far a physics line point is from anything drawn (at its tip / worst). BARE = how far drawn horn is from any physics line (95% / worst)')
    for t in NAMES:
        st=ns['BEETLE_TYPE_STATS'][NAMES.index(t)]; W={}
        sizes=list(itertools.product((8,12,15),(3,5,6))); 
        ps=[math.radians(v) for v in np.linspace(st['pitch_dn'],st['pitch_up'],4)]; ys=[math.radians(v) for v in(st['yaw_min'],0.,st['yaw_max'])]
        tip=collections.defaultdict(list); worst=collections.defaultdict(list); mi=[]
        for (sh,pr),hp,hy in itertools.product(sizes,ps,ys):
            S,o,ms,_=measure(t,sh,pr,hp,hy); mi.append((np.percentile(ms,95),ms.max()))
            for i,q in enumerate(o): tip[i].append(q[0]); worst[i].append(q[1])
        print(f'{t:10s} EMPTY tip/worst per line:',' '.join(f'#{i} {np.median(tip[i]):.1f}..{max(tip[i]):.1f}/{max(worst[i]):.1f}' for i in tip),f'| BARE {np.median([q[0] for q in mi]):.1f} / {max(q[1] for q in mi):.1f}')

"""Long head-on fights: how often the tilt swings back and forth, and what feeds it."""
import sys,os; exec(open('plans/combat_audit_tools/hit_tilt_check.py').read().split("for ty,i in")[0])
L2=open('plans/combat_audit_tools/snap_cycle.py').read(); r=L2[L2.index("def run("):].split("if __name__")[0].replace("pack,_,_,_=contact(a,v)","pack,_,_,inf=contact(a,v)").replace("precomputed_pack=pack)","precomputed_pack=pack,surface=SF(pack,inf)); OBS.append([(b.pitch*math.cos(b.rotation)-b.roll*math.sin(b.rotation))*57.3 for b in (a,v)]+[(b.roll*math.cos(b.rotation)+b.pitch*math.sin(b.rotation))*57.3 for b in (a,v)]+[a.airborne_h,v.airborne_h,pack is not None])")
exec(r); T0=ns['_hit_tilt']; N=[0]; kicks=[]
def T1(b,cx,cy,cz,jx,jy,jz):
    p,q=b.pending_pitch,b.pending_roll; T0(b,cx,cy,cz,jx,jy,jz); dp,dq=b.pending_pitch-p,b.pending_roll-q
    c,s=math.cos(b.rotation),math.sin(b.rotation); kicks.append((ns['physics_frame'],b.color,dp*c-dq*s,dq*c+dp*s,b.airborne_h))
ns['_hit_tilt']=T1
def swings(x,th=5.):   # direction changes bigger than th degrees
    n=0; lo=hi=x[0]; d=0
    for y in x:
        if d>=0 and y<hi-th: n+=d>0; d=-1; lo=y
        elif d<=0 and y>lo+th: n+=d<0; d=1; hi=y
        lo=min(lo,y); hi=max(hi,y)
        if d>0: lo=y
        if d<0: hi=y
    return n
if __name__=='__main__':
    for t in [float(x) for x in os.environ.get('T','0,1').split(',')]:
        P['HIT_TILT']=t; kicks.clear(); S=[]; Q=[]; gaps=[]
        for ta,tv in(('rhino','rhino'),('stag','rhino'),('hercules','stag')):
            for sd in range(2):
                OBS=[]; k0=len(kicks); run(ta,tv,sd); q=np.array(OBS,float); Q.append(q); S.append([swings(q[:,i]) for i in range(4)])
                for col in(5,6): f=[k[0] for k in kicks[k0:] if k[1]==col]; gaps+=list(np.diff(f))
        q=np.vstack(Q); S=np.array(S); K=np.array([k[2:4] for k in kicks]); g=np.array(gaps)
        print(f"HIT_TILT {t}: swings >5 deg per beetle per 10 s: nose {S[:,:2].mean():.0f}, sideways {S[:,2:].mean():.0f} | nose p90 {np.percentile(abs(q[:,:2]),90):.0f} lean p90 {np.percentile(abs(q[:,2:4]),90):.0f} | kicks per beetle {len(K)/12:.0f}, steps between p25/50/75 {np.percentile(g,[25,50,75])}, kick size nose p50/90 {np.round(np.percentile(abs(K[:,0]),[50,90]),1)} lean {np.round(np.percentile(abs(K[:,1]),[50,90]),1)} rad/s | touching {100*q[:,6].mean():.0f}% in air {100*q[:,4:6].mean():.0f}%",flush=True)
        q=Q[0]; print('   nose of one beetle, every 6 steps:',np.round(q[60:360:6,1]).astype(int).tolist()); print('   lean:',np.round(q[60:360:6,3]).astype(int).tolist())

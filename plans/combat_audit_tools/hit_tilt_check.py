"""Hit Tilt: same answer whichever way the beetle faces, sane for every type, no pile-up in 10 s fights. python hit_tilt_check.py"""
import sys,os; exec(open('plans/combat_audit_tools/head_snap.py').read().split("if __name__")[0])
import collections,time
for ty,i in (('rhino',0),('stag',1),('hercules',2),('scorpion',3),('atlas',4),('bombardier',5),('spider',6),('giraffe',7)):
    try:
        out=[]
        for hd in np.linspace(0,2*PI,9)[:-1]:
            row=[]
            for f,h,sd,jf,jy,js in((8,8,0,-30,20,0),(8,1,0,-30,0,0),(0,6,5,0,20,-30),(-8,6,0,30,20,0)):
                b=TB(0,0,hd,5); b.horn_type=ty; b.horn_type_id=i; b.y=0.; b.pending_pitch=b.pending_roll=0.; c,s=math.cos(hd),math.sin(hd)
                ns['_hit_tilt'](b,f*c-sd*s,h,f*s+sd*c,jf*c-js*s,jy,jf*s+js*c)
                row+=[b.pending_pitch*c-b.pending_roll*s,b.pending_roll*c+b.pending_pitch*s]
            out.append(row)
        o=np.array(out); m=[v for k,v in ns['_drawn_mass_cache'].items() if k[0]==ty][0]
        print(f"{ty:10s} middle fwd/high, spread nose/side {np.round(m,1)} | nose,lean rad/s: front high {np.round(o[0][:2],1)} front low {np.round(o[0][2:4],1)} side {np.round(o[0][4:6],1)} behind {np.round(o[0][6:],1)} | differs by facing: {np.ptp(o,0).max():.4f}")
    except Exception as e: print(ty,'ERROR',type(e).__name__,e)
L2=open('plans/combat_audit_tools/snap_cycle.py').read(); r=L2[L2.index("def run("):].split("if __name__")[0].replace("pack,_,_,_=contact(a,v)","pack,_,_,inf=contact(a,v)").replace("precomputed_pack=pack)","precomputed_pack=pack,surface=SF(pack,inf)); OBS.append([D(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))) for b in (a,v)]+[a.airborne_h,v.airborne_h,a.y,v.y,pack is not None])")
exec(r)
for t in (0.,1.):
    P['HIT_TILT']=t; Q=[]
    for ta,tv in(('rhino','rhino'),('stag','rhino'),('hercules','stag')):
        for sd in range(2): OBS=[]; run(ta,tv,sd); Q.append(np.array(OBS,float))
    q=np.vstack(Q); print(f"HIT_TILT {t:.0f}: 10 s head-on x{len(Q)}: tilt p50/90/99/max {np.round(np.percentile(q[:,:2],[50,90,99,100]),0)} | airborne {100*q[:,2:4].mean():.0f}% | touching {100*q[:,6].mean():.0f}% | highest {q[:,4:6].max():.0f}",flush=True)

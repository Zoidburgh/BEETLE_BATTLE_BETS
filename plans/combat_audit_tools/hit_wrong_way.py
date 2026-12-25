# NEW rule only: every grid case where the victim hardly moved or went the wrong way, and what the touch looked like;
# plus how much of the victim's travel is anti-clipping push-out. Run from repo root: ... hit_wrong_way.py [types]
import sys; W=sys.argv[1:] or ['rhino','stag','hercules']; sys.argv=['x','new']+W
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
oh=ns['beetle_hit']; T=[]
def nh(a,v,p,pk,sf):
    if sf is None: return oh(a,v,p,pk,sf)
    nl=math.hypot(sf[4],sf[6]); u=ns['_surface_speed'](a,*sf[:3]); z=ns['_surface_speed'](v,*sf[:3]); r=(u[0]-z[0],u[2]-z[2]); q=(v.vx,v.vz,v.x,v.z)
    cl=-(r[0]*sf[4]+r[1]*sf[6])/max(nl,1e-6); oh(a,v,p,pk,sf); T.append((math.hypot(*r),cl,sf[5],nl,sf[7],math.hypot(v.vx-q[0],v.vz-q[1]),math.hypot(v.x-q[2],v.z-q[3]),u[3],sf[3]))
ns['beetle_hit']=nh; C=collections.Counter(); tot=0
for t in W:
    for part,act,nm in JOB:
        po=ve=0.
        for i,f in enumerate((0.,PI/2,PI,-PI/2)):
            for k,d in enumerate({'horn':(15,19,23),'side':(12,14,16),'butt':(14,17,20)}[part]):
                T.clear(); r=go(t,part,act,f,d,1 if (i+k)%2 else -1)
                if not r: continue
                q=np.array([x[:7] for x in T],float); po+=q[:,6].sum(); ve+=q[:,5].sum()*DT/.12; tot+=1
                if r['along']<.3:
                    c=q[:,1].max(); s=q[:,0].max(); fl=(q[:,3]<.05).mean()
                    why='no direction (two spots cancel)' if fl>.5 else 'touching bit moves AWAY / along the shell (never closes)' if c<.15*s else 'glancing (closes at < 1/3 of its speed)' if c<s/3 else 'weak: closes under 5 u/s' if c<5 else 'real hit, wrong way'
                    C[why]+=1; print(f"{t:9}{nm:24} face {math.degrees(f):4.0f} d{d} | touches {len(q):2} on {T[0][7]:5} speed {s:5.1f} closing best {c:5.1f} | surface up-part {q[:,2].mean():+.1f} flat part {q[:,3].mean():.1f} | gave {q[:,5].sum():4.1f} u/s, pushed out {q[:,6].sum():.2f} | along {r['along']:5.2f} side {r['side']:.2f}")
        print(f"   {t} {nm}: push-out share of travel {po/max(po+ve,1e-6)*100:.0f}%",flush=True)
print(tot,'hits;',dict(C))

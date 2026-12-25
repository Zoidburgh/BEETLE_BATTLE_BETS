# Middle, spread, weight behind each part, clean-hit estimates + is the horn rising while it touches
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
print('shape: middle forward, height, yaw spread^2; share of weight behind a point for a SIDEWAYS push (1 = whole body)')
for t in TID:
    X=np.vstack(GEO[t]); m=X.mean(0); k2=((X[:,0]-m[0])**2+(X[:,2]-m[2])**2).mean(); kn=((X[:,0]-m[0])**2+(X[:,1]-m[1])**2).mean(); ks=((X[:,1]-m[1])**2+(X[:,2]-m[2])**2).mean()
    tip=X[:,0].max(); butt=X[:,0].min(); w=ST[TID[t]]['turn']*RS*1.3; ys=YS*ST[TID[t]]['yaw']; wt=ST[TID[t]]['weight']
    r=lambda L:1/(1+(L-m[0])**2/k2)
    fwd=P['FORWARD_SPEED']*ST[TID[t]]['fwd']; ch=1+ST[TID[t]]['charge']
    print(f"{t:9} middle x{m[0]:.1f} y{m[1]:.1f} spread2 yaw {k2:.0f} nose {kn:.0f} side {ks:.0f} | tip x{tip:.0f} share {r(tip):.2f} turn speed there {w*tip:.1f} +sweep {ys*(tip-3):.1f} | mid horn x10 share {r(10):.2f} | butt x{butt:.0f} share {r(butt):.2f} speed {abs(w*butt):.1f} | walk {fwd:.1f} full charge {fwd*ch:.1f} | weight {wt}")
    # speed gained by an equal standing rhino pushed through its middle: m_eff*v*2/(m_eff+1) /2...
    f=lambda share,v:v*share*wt/(share*wt+1.)
    print(f"          clean non-bouncy hit on a standing rhino, centered: walk {f(1,fwd):.1f} charge {f(1,fwd*ch):.1f} | tip turn {f(r(tip),w*tip):.1f} tip turn+sweep {f(r(tip),w*tip+ys*(tip-3)):.1f} | butt {f(r(butt),abs(w*butt)):.1f} (v/s the victim leaves with)")
# hercules scoop: where does it touch
obc=bc; rec=[]
def bc(a,v,p,**k):
    pk=k.get('precomputed_pack')
    if pk is not None:
        x,y,z=pk[0]/max(pk[3],1),pk[1]/max(pk[3],1),pk[2]/max(pk[3],1); c,s=math.cos(a.rotation),math.sin(a.rotation)
        rx=(x-a.x)*c+(z-a.z)*s; ry=y-a.y; rec.append((ry<5 or (ry<8 and rx>=10),a.horn_pitch_velocity,rx,ry))
    return obc(a,v,p,**k)
for t in TID:
    rec.clear(); 
    for i,f in enumerate((0.,PI/2,PI,-PI/2)):
        for k,d in enumerate((15,19,23)): go(t,'horn','WU',f,d,1 if (i+k)%2 else -1)
    q=np.array(rec,float); print(t,'walk+scoop touches',len(q),'on lower horn',q[:,0].mean().round(2),'horn rising',(q[:,1]>.5).mean().round(2),'at x',q[:,2].mean().round(1),'y',q[:,3].mean().round(1))

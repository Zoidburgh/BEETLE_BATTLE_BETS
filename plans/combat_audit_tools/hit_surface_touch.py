# S1 extra checks: which leg voxels read wrong, error at touch points per motion, real update_physics step against its speeds.
# Run from repo root: python plans/combat_audit_tools/hit_surface_touch.py
exec(open('plans/combat_audit_tools/hit_surface_speed.py').read().split("if __name__=='__main__'")[0])
print('LEGS that read wrong: how far is that leg voxel from a drawn moving-part voxel?')
for t in('bombardier','spider'):
    rng=random.Random(7); far=[];ok=0;n=0
    for sz in SIZES:
        b,draw,lab=make(t,0,sz)
        for _ in range(3):
            pose(b,rng); rates(b,'tail / aim',rng); X=draw(b); R=real(b,draw)
            for i in np.where(lab==1)[0]:
                u=ns['_surface_speed'](b,*X[i]); e=np.linalg.norm(np.array(u[:3])-R[i]); n+=1
                if e>1: far.append((e,np.sqrt(((X[lab==0]-X[i])**2).sum(1)).min(),u[3],np.linalg.norm(R[i])))
    q=np.array([f[:2] for f in far]); parts=collections.Counter(f[2] for f in far)
    print(t,'leg voxels',n,'off by >1:',len(far),dict(parts),'| their distance to a body voxel: avg %.2f max %.2f'%(q[:,1].mean(),q[:,1].max()),'| wrong and NOT inside the body (>0.8):',(q[:,1]>.8).sum(),'worst there',q[q[:,1]>.8][:,0].max() if (q[:,1]>.8).any() else 0)
print('TOUCHES by motion: at the touch point (midpoint of the pairs) / at the middle of this beetle\'s own touching voxels')
rng=random.Random(3); res=collections.defaultdict(list)
for ta in NAMES:
    for tv in NAMES:
        for _ in range(4):
            A,da,_l=make(ta,0,SIZES[0]); pa=list(PIV); V,dv,_l=make(tv,1,SIZES[0]); pv=list(PIV)
            pose(A,rng,.25); pose(V,rng,.25); th=rng.uniform(-3.1,3.1); V.x,V.z,V.y=A.x+45*math.cos(th),A.z+45*math.sin(th),A.y; PIV[:]=pa; XA=da(A); PIV[:]=pv; XV=dv(V); s=0.
            while s<45:
                D=np.sqrt(((XA[:,None]-(XV-(s*math.cos(th),0,s*math.sin(th)))[None])**2).sum(2)); m=D.min()
                if m<.8: break
                s+=max(.1,(m-.75)*.9)
            else: continue
            V.x-=s*math.cos(th); V.z-=s*math.sin(th); XV=XV-(s*math.cos(th),0,s*math.sin(th)); i,j=np.where(D<=1.2); cp=((XA[i]+XV[j])/2).mean(0)
            for b,dr,k,X,pp in((A,da,i,XA,pa),(V,dv,j,XV,pv)):
                PIV[:]=pp
                for w in WHAT:
                    still(b); rates(b,w,rng); tr=real(b,dr)[k]; T=tr.mean(0); u=np.array(ns['_surface_speed'](b,*cp)[:3]); u2=np.array(ns['_surface_speed'](b,*X[k].mean(0))[:3])
                    if np.linalg.norm(T)>.3: res[w].append((np.linalg.norm(T),np.linalg.norm(u-T),np.linalg.norm(u2-T)))
for w in WHAT:
    q=np.array(res[w]); print(f"{w:20} n{len(q):4} speed avg {q[:,0].mean():5.1f} | error at touch point avg {q[:,1].mean():.2f} 95% {np.percentile(q[:,1],95):.2f} worst {q[:,1].max():.2f} | at own voxels avg {q[:,2].mean():.2f} worst {q[:,2].max():.2f}")
print('REAL update_physics step: how far it moved / DT against the speed left in the fields'); D=collections.defaultdict(list); rng=random.Random(5)
for n in range(4000):
    b=ns['Beetle'](0.,0.,rng.uniform(-3,3),5); t=rng.choice(NAMES); b.horn_type=t; b.horn_type_id=TID[t]; air=n%2; b.y=3. if air else 0.; b.on_ground=not air; b.air_gap=3. if air else 0.; b.airborne_h=bool(air)
    b.vx,b.vz=rng.uniform(-12,12),rng.uniform(-12,12); b.vy=rng.uniform(-5,25) if air else 0.; b.pitch,b.roll=rng.uniform(-.8,.8),rng.uniform(-.8,.8); b.pitch_velocity,b.roll_velocity=rng.uniform(-9,9),rng.uniform(-9,9); b.pending_pitch,b.pending_lift=rng.uniform(-3,3),rng.uniform(0,8)*(n%3==0); b.knockback_timer=.2*(n%4==0)
    q=(b.x,b.y,b.z,b.pitch,b.roll); b.update_physics(DT)
    for k,a,c,v in(('x',q[0],b.x,b.vx),('y',q[1],b.y,b.vy),('z',q[2],b.z,b.vz),('pitch',q[3],b.pitch,b.pitch_velocity),('roll',q[4],b.roll,b.roll_velocity)): D[k+(' air' if air else ' ground')].append(abs((c-a)/DT-v))
print({k:(round(max(v),3),sum(x>.01 for x in v)) for k,v in D.items()},'(worst, count of 2000)')

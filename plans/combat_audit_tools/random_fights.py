import sys,collections; sys.argv=[sys.argv[0],sys.argv[1]]
exec(open(sys.argv[1]+'/sim.py').read())
L=src.split('\n'); rng=np.random.default_rng(7); C=collections.Counter; D_=math.degrees
ang=[];cpe=[];nopack=0;ncon=0; yl=C();tl=C();yn=C();tn=C(); wrong=[0,0]; terr=[]; q1=[]; cl=[0,0]; clc=[0,0]; dw=[];dt=[]; big=C(); after=[]; ntouch=0;nf=0
src_w=[];lost=0;errs=0
for mode in('ram','lift','both'):
  for ta in TID:
    for tv in TID:
      for k in range(11):
        try: rows,a,v=fight(rng,ta,tv,mode,65)
        except Exception as e: errs+=1; err=repr(e); continue
        nf+=1; last=None; cont=[r['c'] for r in rows]; ntouch+=any(cont)
        pw=(0,0,0)
        for r in rows:
            w=(r['w'],r['pv'],r['rv'])
            jw=abs(w[0]-pw[0]); jt=math.hypot(w[1]-pw[1],w[2]-pw[2]); dw.append(jw); dt.append(jt)
            yy=C(); tt=C(); tv_=np.zeros(2)
            for c,kk,ln,d in r['log']:
                if c!=6: continue
                if ln>22000:
                    if kk in('angular_velocity','pending_yaw'): yy[ln]+=d
                    if kk in('pending_pitch','pending_roll'): tt[ln]+=abs(d); tv_[0 if kk=='pending_pitch' else 1]+=d
            for ln,d in yy.items(): yl[ln]+=abs(d); yn[ln]+=1
            for ln,d in tt.items(): tl[ln]+=d; tn[ln]+=1
            if jw>2 and yy: big[max(yy,key=lambda q:abs(yy[q]))]+=1
            if r['c']:
                ncon+=1; last=r['s']; clc[1]+=1; clc[0]+=r['clamp']>=7.9
                if np.hypot(*tv_)>0: q1.append(np.hypot(*tv_))
                cp,n=r['info']; 
                if r['pack'][3]==0: nopack+=1
                else: cpe.append(math.hypot(r['pack'][0]/r['pack'][3]-cp[0],r['pack'][2]/r['pack'][3]-cp[2]))
                if n is not None:
                    cn=np.array([r['a'][0]-r['v'][0],r['a'][2]-r['v'][2]]); cn/=np.linalg.norm(cn)
                    ang.append(D_(math.acos(max(-1,min(1,cn[0]*n[0]+cn[1]*n[2])))))
                    rx,rz=cp[0]-r['v'][0],cp[2]-r['v'][2]; need=-(rx*n[2]-rz*n[0]); got=sum(yy.values())
                    if abs(got)>.3 and abs(need)>1: wrong[1]+=1; wrong[0]+= got*need<0
                adv=[l for l in tt if 24360<l<24460]
                if adv:
                    rx,rz=cp[0]-r['v'][0],cp[2]-r['v'][2]; e=np.array([rx,-rz]); 
                    if np.linalg.norm(e)>2 and np.linalg.norm(tv_)>.2:
                        terr.append(D_(math.acos(max(-1,min(1,float(e@tv_/np.linalg.norm(e)/np.linalg.norm(tv_)))))))
            pw=w
pc=lambda x,*q:[round(float(np.percentile(x,i)),2) for i in q]
print('fights',nf,'touched',ntouch,'errs',errs, err if errs else '','contact steps',ncon)
print('hit direction error deg p50/75/90',pc(ang,50,75,90),'share>45:',round(np.mean(np.array(ang)>45),2))
print('no shared column -> contact point falls back to midpoint:',round(nopack/ncon,2),' contact pt err voxels p50/90',pc(cpe,50,90))
print('yaw push wrong direction vs real surface:',wrong[0],'/',wrong[1])
print('tilt axis error when lifting (0=right,180=opposite) p10..90',pc(terr,10,25,50,75,90),len(terr))
print('tilt queued per contact step rad/s p50/75/90/max',pc(q1,50,75,90,100))
print('tilt at clamp during contact',round(clc[0]/clc[1],2))
print('spin change per step rad/s p90/99/max',pc(dw,90,99,100),' tilt',pc(dt,90,99,100))
for nm,l,n in(('YAW',yl,yn),('TILT',tl,tn)):
    tot=sum(l.values()); print(nm)
    for ln,d in l.most_common(9): print(f"  {100*d/tot:4.0f}% n={n[ln]:4d} avg {d/n[ln]:.2f} L{ln} {L[ln-1].strip()[:95]}")
print('lines behind spin jumps >2 rad/s in a step',[(k,c,L[k-1].strip()[:50]) for k,c in big.most_common(5)])

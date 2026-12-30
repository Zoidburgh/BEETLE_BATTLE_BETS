# How well do scorpion / bombardier bots shoot? Real hit physics (bot_duel_check.py) + the drops worked out here like the game's kernels (fan, scatter, flight, floor, +-1 voxel
# hit, the game's own _drop_hit). Shots per minute, share of drops that hit, what it does. OLD=<source> for the brain before. Run from repo root: ... [seconds] [fights] [board,board] [foe ...]
import sys; SHOT_ARGV=sys.argv[1:]; sys.argv=['x']
exec(open('plans/combat_audit_tools/bot_duel_check.py').read().split("if __name__=='__main__'")[0]); SEC=float(SHOT_ARGV[0]) if SHOT_ARGV else 30.; NF=int(SHOT_ARGV[1]) if len(SHOT_ARGV)>1 else 4; BO=SHOT_ARGV[2].split(',') if len(SHOT_ARGV)>2 else ['flat','bridge','crater']; FOE=SHOT_ARGV[3:] or ['rhino','spider']
FN={'_drop_hit','get_bombardier_rear_position','get_scorpion_tail_tip_position','scorpion_tail_tip_offsets','scorpion_tail_params','_slot_body_dims'}
for q in ast.parse(open('beetle_physics.py',encoding='utf-8').read()).body:
    if isinstance(q,ast.FunctionDef) and q.name in FN or isinstance(q,ast.Assign) and any(isinstance(t,ast.Name) and (t.id.startswith(('SPRAY_','VENOM_')) and t.id!='SPRAY_BATCH' or t.id=='RENDER_Y_OFFSET') for t in q.targets): exec(compile(ast.Module([q],[]),'bp','exec'),ns)
ns['_slot_body_dims']=lambda s:(12,6); RY=ns['RENDER_Y_OFFSET']; AMMO=('spray_charges','spray_cooldown','venom_charges','venom_cooldown','spray_burst_remaining','venom_burst_remaining','spray_burst_back')
class W: pass
w=W(); rs=np.random.default_rng(1)
def reset():
    w.p=np.zeros((0,3)); w.v=np.zeros((0,3)); w.life=np.zeros(0); w.own=np.zeros(0,int); w.ven=np.zeros(0,bool); w.shots=[0,0]; w.drops=[0,0]; w.hit=[0,0]; w.hs=[]; w.cost=[]
    for n,v in zip(AMMO,(1,0.,1,0.,0,0,False)):
        l=[v]*4
        for g in(NEW,OLD,ns): g[n]=l
    w.re=[0.]*4
def floor(x,z): i=np.clip(np.floor(x+64).astype(int),0,127); k=np.clip(np.floor(z+64).astype(int),0,127); return ns['floor_height_np'][i,k]
def fire(B,Q,touch,BR):
    for i,b in enumerate(B):
        k=b.horn_type_id
        if k not in(3,5): continue
        q=Q[i]; nm='spray' if k==5 else 'venom'; ch,cd,bu=ns[nm+'_charges'],ns[nm+'_cooldown'],ns[nm+'_burst_remaining']; N=ns[nm.upper()+'_BURST_PARTICLES']
        if k==5: a=ns['spray_aim']; a[i]=max(-1.,min(1.,a[i]+((q>>6&1)-(q>>7&1))*ns['SPRAY_AIM_SPEED']*DT))
        go=(q&48) if k==5 else (q&128)
        if go and ch[i]>0 and cd[i]<=0: ch[i]-=1; cd[i]=ns[nm.upper()+'_COOLDOWN']; bu[i]=N; w.shots[i]+=1; ns['spray_burst_back'][i]=k==5 and not q&16; t=B[1-i]; w.hs.append((i,math.hypot(t.x-b.x,t.z-b.z)))
        cd[i]=max(0.,cd[i]-DT)
        if ch[i]<1 and bu[i]<=0:
            w.re[i]+=DT
            if w.re[i]>=3: ch[i]=1; w.re[i]=0.
        n=min(2 if k==5 else 3,bu[i])
        for j in range(n):
            si=N-bu[i]+j; jx=ns[nm.upper()+'_FAN_JITTER']; jy=ns['SPRAY_VERT_JITTER'] if k==5 else jx; sp=ns[nm.upper()+'_SPEED']; U=rs.random(6)
            if k==5: o=ns['get_bombardier_rear_position'](b); back=ns['spray_burst_back'][i]; an=b.rotation+(PI if back else 0)+(.04 if si%2==0 else -.04); ay=(-1 if back else 1)*ns['spray_aim'][i]*14; lay=0.; L=1.2
            else: o=ns['get_scorpion_tail_tip_position'](b,12,6); ai=si//2; kk=(ai+1)//2; an=b.rotation+(kk if ai%2 else -kk)*.2/5; ay=-28.5; lay=.5 if si%2 else -.5; L=1.5
            an+=(U[0]-.5)*.17*jx; sp*=1+(U[1]-.5)*.2*jx
            w.p=np.vstack((w.p,[(o[0]+(U[2]-.5)*2*jx,o[1]-RY+lay+U[3]*jy,o[2]+(U[4]-.5)*2*jx)])); w.v=np.vstack((w.v,[(math.cos(an)*sp,15+ay+U[5]*5*jy,math.sin(an)*sp)])); w.life=np.append(w.life,L+rs.random()*.3); w.own=np.append(w.own,i); w.ven=np.append(w.ven,k==3)
        bu[i]-=n; w.drops[i]+=n
    if not len(w.life): return
    w.life-=DT; w.v[:,1]-=15*DT; w.p+=w.v*DT; g=floor(w.p[:,0],w.p[:,2]); w.life[(g>-500)&(w.p[:,1]<g)&(w.p[:,1]>g-3)]=0
    for i,b in enumerate(B):
        m=np.flatnonzero((w.own!=i)&(w.life>0)&(np.abs(w.p-(b.x,b.y+3,b.z)).max(1)<32))
        if len(m):
            for k in m[(np.abs(w.p[m,None]-PV(b)[None]).max(2)<1.5).any(1)]:
                h=math.hypot(w.v[k,0],w.v[k,2]); ns['_drop_hit'](b,w.p[k,0],w.p[k,1]+RY,w.p[k,2],w.v[k,0]/h,w.v[k,2]/h,bool(w.ven[k]),P); w.life[k]=0; w.hit[w.own[k]]+=1
    k=(w.life>0)&(w.p[:,1]>-30); w.p,w.v,w.life,w.own,w.ven=w.p[k],w.v[k],w.life[k],w.own[k],w.ven[k]
if __name__=='__main__':
    t0=T0_.time()
    for who in(('OLD','NEW') if os.environ.get('OLD') else ('NEW',)):
        keep=(NEW,OLD)
        if who=='OLD': NEW,OLD=OLD,NEW
        for a in BO:
            put(a)
            for me in('scorpion','bombardier'):
                for foe in FOE:
                    Z=np.zeros(8); kk=[]; T=0.; ns_=0
                    for f in range(NF):
                        reset(); new=f%2; ty=[foe,foe]; ty[new]=me; tt=T0_.perf_counter(); R,_=duel(a,ty,f,fire); T+=T0_.perf_counter()-tt; Z+=(w.shots[new],w.drops[new],w.hit[new],R[1-new]['fell'],R[new]['fell'],R[1-new]['tip']/60,R[1-new]['lift']/60,sum(d for i,d in w.hs if i==new)); kk+=[(pace(R[new]['keys'],3),pace(R[new]['keys'],12),pace(R[new]['keys'],192))]
                    mi=SEC*NF/60; print('%s %-7s %-10s vs %-7s shots/min %4.1f from %2.0f away, drops that hit %3.0f%% = %3.0f a minute | per min: foe fell %.1f, itself %.1f, foe tipped %.1f s, lifted %.1f s | keys/s worst: drive %d turn %d aim %d'%(who,a,me,foe,Z[0]/mi,Z[7]/max(1,Z[0]),100*Z[2]/max(1,Z[1]),Z[2]/mi,Z[3]/mi,Z[4]/mi,Z[5]/mi,Z[6]/mi,*[max(q[j][1] for q in kk) for j in(0,1,2)]),flush=True)
        NEW,OLD=keep
    print('%.0f s'%(T0_.time()-t0))

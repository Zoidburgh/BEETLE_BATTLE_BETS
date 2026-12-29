# HARD THROWS ONTO SLOPES: every type thrown up / sideways with spin, lands and rolls on the real sloped arenas (floor block as in slope_fights_check). How deep in the
# ground does it get, how long, and is it by speed, by turning or by the ground rising? args: [throws per arena] [arena ...]; BP_SRC=<source> to compare
import sys; _A=sys.argv[1:]; N_=int(_A[0]) if _A else 40; AR=_A[1:] or ['koth','slope_test','ridge','halfpipe','crater','saddle']
src=open('plans/combat_audit_tools/slope_fights_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0]; sys.argv=['x','1','1']; exec(src)
def throw(a,seed,secs=3.):
    rng=np.random.default_rng(seed); M=ns['floor_height_np']; on=np.argwhere(M>-500)
    while True:
        i,k=on[rng.integers(len(on))]
        if math.hypot(i-63.5,k-63.5)<36: break
    t=NAMES[seed%8]; b=mk(t,i-63.5,k-63.5,rng.uniform(-3,3),5); b.slope_gx=b.slope_gz=0.
    for _ in range(4):
        q=TS(b)
        if q: b.pitch,b.roll=math.atan(q[1]),-math.atan(q[2]); b.y+=.6-low(b)
    w=rng.uniform(0,6.28); v=rng.uniform(10,45); b.vx,b.vz,b.vy=v*math.cos(w),v*math.sin(w),rng.uniform(30,65); b.pitch_velocity,b.roll_velocity,b.angular_velocity=rng.uniform(-9,9),rng.uniform(-9,9),rng.uniform(-5,5); b.on_ground=False; b.launch_vy_timer,b.launch_vy_cap=1.,80.; b.y+=2.; b.air_gap=2.; b.airborne_h=True      # (a real launch, off its feet)
    ns['beetles']=[b]; ns['active_player_count']=1; R=[]
    for s in range(int(secs*60)):
        ns['physics_frame']+=1; b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b._own_v0=(b.vx,b.vz)
        if b.air_gap<=.5: g=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*g; b.vz-=b.slope_gz*g
        pre=(b.vx,b.vy,b.vz,b.pitch,b.roll); b.rotation+=b.angular_velocity*DT; b.update_physics(DT); b.in_horn_collision=False; turn=math.degrees(math.hypot(b.pitch-pre[3],b.roll-pre[4]))
        if not ground(b): break
        R.append((b.sunk,math.hypot(b.vx,b.vz),b.vy,turn,b.slope_gx*b.vx+b.slope_gz*b.vz,math.degrees(math.hypot(b.pitch-b._f[0],b.roll-b._f[1])),b.air_gap,pre[1],b.x,b.z,b.horn_in))
    return t,np.array(R,float).reshape(-1,11)
if __name__=='__main__':
    ALL=[]; HORN=[]
    for a in AR:
        board(a); st=0; d=[0,0,0]; big=0.; hi=[]; hd=[0,0,0]; hb=0.
        for q in range(N_):
            t,R=throw(a,q); st+=len(R)
            if not len(R): continue
            for n,l in enumerate((1.,2.,4.)): d[n]+=int((R[:,0]>l).sum())
            hi.append(R[:,6].max()); hb=max(hb,R[:,10].max())
            for n,l in enumerate((1.,2.,4.)): hd[n]+=int((R[:,10]>l).sum())
            hm=R[:,10].argmax(); HORN.append((R[hm,10],a,q,t,int((R[:,10]>1).sum()),R[max(0,hm-3):hm+1]))
            m=R[:,0].argmax(); big=max(big,R[m,0]); k=np.where(R[:,0]>1)[0]; run=0
            for g in np.split(k,np.where(np.diff(k)>1)[0]+1): run=max(run,len(g))
            ALL.append((R[m,0],a,q,t,run,R[max(0,m-3):m+1]))
        print('%-10s %d throws, %.0f s | in the ground >1: %.2f%% >2: %.2f%% >4: %.2f%% of the time, deepest %.1f | HORN in it >1: %.2f%% >2: %.2f%% >4: %.2f%%, deepest %.1f | flew %.0f high (median)'%(a,N_,st/60,*(100*x/max(1,st) for x in d),big,*(100*x/max(1,st) for x in hd),hb,np.median(hi)),flush=True)
    ALL.sort(key=lambda e:-e[0]); print('deepest (4 steps up to it: sunk / speed / climb asked / turned deg / tilt off the ground / vy before)')
    for e in ALL[:10]: print('  %.1f %s seed %d %s, %d steps in a row:'%e[:5],' | '.join('%.1f / %.0f / %.0f / %.0f / %.0f / %.0f'%(r[0],r[1],r[4],r[3],r[5],r[7]) for r in e[5]))
    HORN.sort(key=lambda e:-e[0]); print('horn deepest')
    for e in HORN[:10]: print('  %.1f %s seed %d %s, %d steps over 1:'%e[:5],' | '.join('%.1f / %.0f / %.0f / %.0f / %.0f / %.0f'%(r[10],r[1],r[4],r[3],r[5],r[7]) for r in e[5]))

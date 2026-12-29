# THE LIP ARENAS: beetles shoved over the lip in every direction, tumbling or not, then left alone or pressing back for 6 s. How does it end, does it hang somewhere?
# Counts: stuck = still off its feet / falling at the end; wiggle = steps with carried <-> falling flips; floats = nothing of it within 1.5 of the board but not falling down;
# snaps = real turns over 12 deg in a step; pops = up by over 1 in a step. BP_SRC=<source> for before / after. Run from repo root: lip_stuck_check.py <type> [n]
import sys; T=sys.argv[1]; NN=int(sys.argv[2]) if len(sys.argv)>2 else 24; sys.argv=['x']
exec(open('plans/combat_audit_tools/lip_save_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
rng=np.random.default_rng(5); C=dict(back=0,fell=0,stuck=0); SN=[]; flips=snaps=pops=0; worst=0.; tm=[]; W=lambda q:(q+math.pi)%(2*math.pi)-math.pi
for n in range(NN):
    a=('lip_circle','lip_yinyang')[n%2]; load(a); r=(28. if a=='lip_circle' else (50. if n%4==1 else 41.)); w=rng.uniform(0,6.283); out=w if not(a=='lip_yinyang' and n%4==3) else w+math.pi
    x,z=r*math.cos(w),r*math.sin(w); yaw=rng.uniform(0,6.283); v=rng.uniform(8,26); lift=rng.choice([0.,0.,8.,14.]); sp=rng.choice([0.,0.,6.]); press=n%3
    b=mk(T,x,z,yaw); b.index=0; ns['beetles']=[b]; [step(b,T,0,0) for _ in range(6)]; COG(b)
    b.vx,b.vz=v*math.cos(out),v*math.sin(out); b.knockback_timer=.7; b.knockback_cap_hit=v; b.slip_timer=.7; b.slip_left=0.; b.knock_dir=(math.cos(out),math.sin(out))
    if lift: b.vy=lift; b.on_ground=False; b.airborne_h=b.feet_off=True
    if sp: q=rng.uniform(0,6.283); b.pitch_velocity=sp*math.cos(q); b.roll_velocity=sp*math.sin(q)
    M0=ns['_turns'](('y',b.rotation),('z',b.pitch),('x',b.roll)); was=False; p0=(b.pitch,b.roll,b.y); end='stuck'; bad=0
    for s in range(360):
        d=0.
        if press and s>12: f=-(math.cos(b.rotation)*math.cos(out)+math.sin(b.rotation)*math.sin(out)); d=math.copysign(1.,f)
        ok=step(b,T,d,0)
        if not ok: end='fell'; break
        if not b.no_floor_below: COG(b)
        flips+=b.no_floor_below!=was; was=b.no_floor_below; M=ns['_turns'](('y',b.rotation),('z',b.pitch),('x',b.roll)); j=math.degrees(math.acos(max(-1.,min(1.,(np.trace(M@M0.T)-1)/2)))); M0=M; snaps+=j>12.; SN.append((round(j),n,s,'FALL' if b.no_floor_below else 'on',round(b.y,1),round(math.degrees(p0[0])),round(math.degrees(p0[1])),round(math.degrees(b.pitch)),round(math.degrees(b.roll)))) if j>12. else None; worst=max(worst,j); pops+=b.y-p0[2]>1.; p0=(b.pitch,b.roll,b.y)
        rd=math.hypot(b.x,b.z); 
        if not b.no_floor_below and abs(W(b.pitch))+abs(W(b.roll))<1.2: bad=0
        else: bad+=1
    if end=='stuck' and bad<30: end='back'
    C[end]+=1
    if end=='fell': tm.append(s/60)
    if end=='stuck': print('   stuck: trial',n,a,'x %.1f y %.1f z %.1f tilt %.0f %.0f'%(b.x,b.y,b.z,math.degrees(b.pitch),math.degrees(b.roll)))
print('%-10s'%T,C,'| fell after %.1f s (longest %.1f)'%(np.mean(tm) if tm else 0,max(tm) if tm else 0),'| flips',flips,'snaps',snaps,'worst %.0f'%worst,'pops',pops)

if 'list' in sys.argv or __import__('os').environ.get('LIST'): print(*SN,sep='\n')

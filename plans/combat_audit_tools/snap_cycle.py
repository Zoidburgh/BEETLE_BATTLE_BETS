"""Two beetles hold forward at each other for 10 s (flat). Every sudden change of speed: when, how big, which code line."""
import sys,collections; T='plans/combat_audit_tools'; sys.argv=['x',T]; exec(open(T+'/sim.py').read())
P['REAL_SHAPES']=2.; L=src.split('\n'); TRACK.update({'vx','vz'}); D=math.degrees
def run(ta,tv,seed,steps=600,show=False):
    rng=np.random.default_rng(seed); 
    for k in('horn_cross_sign_prev','_pair_tip_blend','horn_cross_fire_frame'):
        if k in ns: ns[k].clear()
    a=mk(ta,-20,rng.uniform(-3,3),rng.uniform(-.2,.2),5); v=mk(tv,20,rng.uniform(-3,3),PI+rng.uniform(-.2,.2),6); ns['beetles']=[a,v]; ns['active_player_count']=2; h=[0.,0.]; ev=[]; tr=[]
    for s in range(steps):
        ns['physics_frame']+=1; i_=P['MOMENT_OF_INERTIA_FACTOR']*16; V0=[(b.vx,b.vz) for b in(a,v)]; K0=[getattr(b,'knockback_timer',0.) for b in(a,v)]; X0=[(b.x,b.z) for b in(a,v)]
        LOG.clear(); TB.on=True
        for i,b in enumerate((a,v)):
            o=(v,a)[i]; b.save_previous_state(); st=ST[b.horn_type_id]; b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=i_*st['weight']; rt=P.get('SPEED_RAMP_TIME',2.)*st['ramp_time']
            if b.airborne_h: h[i]=0.
            else: h[i]+=DT
            b.air_no_traction=b.airborne_h; b.forward_bonus=min(st['charge'],h[i]/rt*st['charge'])
            w=math.atan2(o.z-b.z,o.x-b.x); d=(w-b.rotation+PI)%(2*PI)-PI; b.rotation+=max(-1.5*DT,min(1.5*DT,d))
            f=120*(1+b.forward_bonus)*st['accel']/st['weight']*ns['_air_grip'](b)*(0. if b.airborne_h else 1.); b.apply_force(f*math.cos(b.rotation),f*math.sin(b.rotation),DT)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT)
        for b in(a,v): floorstep(b)
        pack,_,_,_=contact(a,v); bc(a,v,P,precomputed_collision=1 if pack else 0,precomputed_pack=pack); TB.on=False
        for i,b in enumerate((a,v)):
            dv=math.hypot(b.vx-V0[i][0],b.vz-V0[i][1]); c=collections.defaultdict(lambda:[0.,0.])
            for col,k,ln,q in LOG:
                if col==b.color and k in('vx','vz'): c[ln][k=='vz']+=q
            top=max(c.items(),key=lambda e:math.hypot(*e[1]))[0] if c else 0
            fw=b.vx*math.cos(b.rotation)+b.vz*math.sin(b.rotation); fw0=V0[i][0]*math.cos(b.rotation)+V0[i][1]*math.sin(b.rotation)
            tr.append((s,i,fw,b.y,b.airborne_h,b.forward_bonus,getattr(b,'knockback_timer',0.),pack is not None))
            if dv>4: ev.append((s,i,round(fw0,1),round(fw,1),top,round(K0[i],2),pack is not None,b.airborne_h))
    return ev,tr
if __name__=='__main__':
    C=collections.Counter(); A=collections.defaultdict(list); gaps=[]; ends=[]
    for ta,tv in(('rhino','rhino'),('stag','rhino'),('hercules','rhino'),('hercules','stag')):
        for sd in range(4):
            ev,tr=run(ta,tv,sd)
            for i in(0,1):
                h=[e for e in ev if e[1]==i]; big=[e for e in h if e[3]-e[2]<-6]; gaps+= [b_[0]-a_[0] for a_,b_ in zip(big,big[1:]) if b_[0]-a_[0]>3]
                for e in h: C[e[4]]+=1; A[e[4]].append(e[3]-e[2])
            if sd==0 and tv=='rhino':
                print('---',ta,tv); [print('  t=%.2fs beetle %d forward speed %.1f -> %.1f  line %d window left %.2f touching %s air %s'%(e[0]/60,)+e[1:]) if 0 else print('  t=%.2fs'%(e[0]/60),e[1:]) for e in ev[:26]]
    print('sudden changes (>4 in one step) by code line:'); [print('  ',n,'x line',ln,'forward change p10/50/90',np.round(np.percentile(A[ln],[10,50,90]),1),L[ln-1].strip()[:90]) for ln,n in C.most_common(10)]
    g=np.array(gaps)/60; print('time between big knock-backs (s): p10/25/50/75/90',np.round(np.percentile(g,[10,25,50,75,90]),2),'n',len(g)); print(np.histogram(g,bins=np.arange(0,3.2,.2))[0])

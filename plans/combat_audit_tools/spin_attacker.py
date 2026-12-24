# args: tools-dir seed fights [params]. The ATTACKER's own spin (what the player feels): straight in, or turning its horn into the other beetle. Reversal = spun against its own steering.
import sys,warnings,collections; warnings.filterwarnings('ignore'); D_=sys.argv[1]; t=open(D_+'/sim.py').read()
a="        LOG.clear(); TB.on=True\n"; assert t.count(a)==1
t=t.replace(a,"        if SW[0]:\n            e=(math.atan2(v.z-a.z,v.x-a.x)-a.rotation+PI)%(2*PI)-PI; SD=SW[0] if s<25 else (1 if e>0 else -1); a.rotation+=SD*RS*ST[a.horn_type_id]['turn']*DT; STEER[0]=SD\n"+a).replace("rows.append(dict(","rows.append(dict(wa=a.angular_velocity,ra=a.rotation,sd=STEER[0],"); SW=[0]; STEER=[0]; exec(t); RS=ns['ROTATION_SPEED']
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
Ls=src.split('\n'); rng=np.random.default_rng(int(sys.argv[2])); P.update(eval((sys.argv[4:5] or ['{}'])[0]))
for ta in('rhino','stag','hercules'):
    for mode in('straight','swing'):
        J=[];W_=[];by=collections.Counter();n=st=rev=0;lev=[]
        for tv in('rhino','stag','hercules'):
            for i in range(int(sys.argv[3])):
                SW[0]=0 if mode=='straight' else (1 if i%2 else -1); ns['physics_frame']+=1000; rows,a,v=fight(rng,ta,tv,'both',90); pw=0.
                for r in rows:
                    d=r['wa']-pw; pw=r['wa']; W_.append(abs(pw))
                    if not r['c']: continue
                    st+=1; J.append(abs(d)); rev+=(r['sd']*r['wa']<-1.); g=collections.Counter()
                    if r['info']: lev.append(math.hypot(r['info'][0][0]-r['a'][0],r['info'][0][2]-r['a'][2]))
                    for c,q,l,x in r['log']:
                        if c==5 and l>22000 and q in('angular_velocity','pending_yaw'): g[l]+=x
                    if abs(d)>1.: n+=1
                    for l,x in g.items(): by[l]+=abs(x)
        print(f"{ta:9s}{mode:9s} contact steps {st:3d} | jumps >1 rad/s {n} ({100*n/max(st,1):.0f}%) p90 {np.percentile(J,90):.1f} max {max(J):.1f} | fastest {max(W_):.1f} rad/s | spun against steering {100*rev/max(st,1):.0f}% | contact distance {np.mean(lev):.1f} |",{l:round(x/max(st,1),2) for l,x in by.most_common(3)})

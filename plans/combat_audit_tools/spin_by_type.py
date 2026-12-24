# args: tools-dir seed fights. One-step spin jumps (>1.5 rad/s) per beetle type and the code line that caused each. Both beetles drive; 'lift' mix.
import sys,warnings,collections; warnings.filterwarnings('ignore'); D_=sys.argv[1]; exec(open(D_+'/sim.py').read())
hd=open(D_+'/hit_power_fights.py').read(); cs=ns['collision_stats']; oc=contact; SF=[None]; obc=bc; OV=[]; exec(hd[hd.index('def contact('):hd.index('for k in(KK,)')])
Ls=src.split('\n'); rng=np.random.default_rng(int(sys.argv[2])); ov=(sys.argv[4:5] or ['{}'])[0]; P.update(eval(ov))
for tv in('rhino','stag','hercules'):
    n=st=0; by=collections.Counter(); mx=collections.defaultdict(float); mag=[]; opp=collections.Counter(); turn=[]
    for ta in('rhino','stag','hercules'):
        for m in('lift','both'):
            for i in range(int(sys.argv[3])):
                ns['physics_frame']+=1000; rows,a,v=fight(rng,ta,tv,m,80); st+=sum(r['c'] for r in rows); pw=0.
                for r in rows:
                    d=r['w']-pw; pw=r['w']; turn.append(abs(r['w']))
                    if abs(d)>1.5 and r['c']:
                        n+=1; mag.append(abs(d)); opp[ta]+=1; g=collections.Counter()
                        for c,q,l,x in r['log']:
                            if c==6 and q=='angular_velocity' and l>22000: g[l]+=x
                        if g: l=max(g,key=lambda k:abs(g[k])); by[l]+=1; mx[l]=max(mx[l],abs(g[l]))
    print(f'{tv:9s} hit: contact steps {st}, spin jumps {n} = {100*n/max(st,1):.1f}% | size p50/max',np.round([np.median(mag),max(mag)],1) if mag else '-','| from',dict(opp),'| fastest spin %.1f'%max(turn))
    for l,k in by.most_common(4): print('     ',k,'x L',l,'max %.1f'%mx[l],Ls[l-1].strip()[:95])

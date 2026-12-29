# Slope pull, old (0) vs real shape: standing still, walking up / down even slopes, climbing the slope_test wall. Run from repo root.
import sys; sys.argv=['x','slope_test']; exec(open('plans/combat_audit_tools/ground_hit_check.py',encoding='utf-8').read().split("\nfor w in(0.,1.):")[0])
load('slope_test')
for w in(0.,.5,1.):
    P['SLOPE_PULL']=w; print('-- pull',w or 'old')
    for t in('rhino','hercules','spider') if 'spider' in G else ('rhino','hercules','scorpion'):
        o=[]
        for m in(.09,.18,.36,.84,1.73,2.4):
            slope(m); r=[]
            for y,dr in((0.,0),(0.,1),(math.pi,1)):
                b=mk(t,0.,0.,y); [step(b,t,dr,0) for _ in range(60)]; r.append(-b.vx if dr==0 else b.vx*(1 if y==0. else -1))
            o.append('%2.0f deg: %4.1f / %4.1f / %4.1f'%(math.degrees(math.atan(m)),*r))
        print('  %-9s stands: slides / walks up / down '%t,' | '.join(o))
    load('slope_test'); print('  climbing the wall, highest y:',' '.join('%s %s'%(t,'/'.join('%.1f'%climb(t,16.,2.,math.pi/2-a)[0] for a in(0.,.5,-.8))) for t in TY))

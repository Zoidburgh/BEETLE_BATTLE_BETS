# 45 laser hits all around each beetle: how even they are and which fly far. POW=<power> PRESS=<share>. Run from repo root.
exec(open('plans/combat_audit_tools/laser_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
import random,re
if os.environ.get('POW'): BEAM=(8.,float(os.environ['POW']))
R=random.Random(4)
for t in ('rhino','hercules','scorpion'):
    L=[]
    for i in range(45):
        a=R.uniform(0,6.283); d=R.uniform(0,17); x,z=d*math.cos(a),d*math.sin(a); head=None if d<9 and i%2 else 0
        s=zap(t,x,z,head); m=[float(q) for q in re.findall(r'-?\d+\.?\d*',s)]; L.append((m[0],m[1],m[2],m[3],m[4],round(x),round(z),head))
    v=sorted(q[0] for q in L); print(t,'moved: min %.0f, quarter %.0f, middle %.0f, 3/4 %.0f, max %.0f'%(v[0],v[11],v[22],v[33],v[-1]))
    for q in sorted(L,reverse=True)[:6]: print('    far %5.1f high %4.1f tilt %3.0f turn %5.0f speed %3.0f beam at %s,%s %s'%(q[:7]+('on top' if q[7] is None else 'floor',)))

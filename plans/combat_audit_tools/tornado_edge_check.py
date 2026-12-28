# TORNADO PAST THE EDGE / OVER A HOLE, with the edge's tipping push (calculate_edge_tipping_kernel, copied here in numpy) as in the game:
# board = x < 0. How long upside down, how long held. Run from repo root: ... tornado_edge_check.py [types]   (BP_SRC=<older source> for before)
import sys; A=sys.argv[1:]; sys.argv=['x','none']; exec(open('plans/combat_audit_tools/hazard_check.py',encoding='utf-8').read().split("if WHAT=='sandstorm':")[0])
N.setdefault('air_ground_np',None); FREE=hasattr(N['Beetle'],'_carried_by_air') and 'and not b._carried_by_air():  # No floor' in S; floor0=floorstep
def push(b,void,dt=DT):
    v=N['_placed_voxels'](b); c=v.mean(0); o=void(v)
    if not o.any(): return
    f=o.sum()*N.get('EDGE_TIPPING_STRENGTH',.51); l=v[o][:,[0,2]]-c[[0,2]]; d=np.hypot(l[:,0],l[:,1]); i=np.argsort(-d)[:3]
    for k in i:
        if d[k]>d[i[0]]*.9: b.vy-=f*dt; b.pitch_velocity-=l[k,0]*f/b.pitch_inertia*dt; b.roll_velocity+=l[k,1]*f/b.roll_inertia*dt
def edgefloor(void):
    def g(b):
        if void(np.array([[b.x,0.,b.z]]))[0]:
            b.no_floor_below=True; b.air_gap=max(b.air_gap,0.) if b.y<1 else 999.; b.airborne_h=True
            if not(FREE and b._carried_by_air()): push(b,void)
        else: b.no_floor_below=False; floor0(b)
    return g
if __name__=='__main__':
    for t in A or TYPES:
        for lab,void,tx in (('past the edge',lambda v:v[:,0]>0.,2.),('over a hole (radius 10)',lambda v:np.hypot(v[:,0],v[:,2])<10.,0.)):
            R=[]; floorstep=edgefloor(void)
            for d in (6.,12.,16.):
                for a in (2.2,3.1,4.0):
                    for f in (0.,1.6,3.1,4.7):
                        r=dict(flip=0.,ins=0.,tilt=0.,top=0.)
                        def step(k,b):
                            N['tornado_air'](tx,0.,DT,P); u=math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))); i=b.y>5 and math.hypot(b.x-tx,b.z)<18
                            r['ins']+=DT*i; r['flip']+=DT*(i and u>100); r['tilt']=max(r['tilt'],u*i); r['top']=max(r['top'],b.y); return []
                        run('none',5.,lambda:beetle(t,tx+d*math.cos(a),d*math.sin(a),f),step); R.append(r)
            g=lambda k:np.array([q[k] for q in R]); print('%-10s %-24s upside down %2d of %d rides, worst %.1f s | tilt median %.0f, worst %.0f | held median %.1f, worst %.1f s | top median %.0f'%(t,lab,(g('flip')>.05).sum(),len(R),g('flip').max(),np.median(g('tilt')),g('tilt').max(),np.median(g('ins')),g('ins').max(),np.median(g('top'))),flush=True)

# The WHOLE fall over an edge, to 25 below: how much of the beetle is inside the board (top 0.5, THICK deep), how far it swings under it. BP_SRC=<source> to compare. Run from repo root.
import sys; A=sys.argv[1:]; sys.argv=['x','rhino']; exec(open('plans/combat_audit_tools/edge_fall_check.py',encoding='utf-8').read().split("\nif __name__=='__main__'")[0])
THICK=float(os.environ.get('THICK','3'))
def inside(b):
    v=N['_placed_voxels'](b,True); on=ON(v); y=v[:,1]; s=on&(y<.2)&(y>.5-THICK); d=0.
    if s.any(): d=float((LIP-v[s,0]).max())
    u=on&(y<=.5-THICK); return int(s.sum()),d,float((LIP-v[u,0]).max()) if u.any() else 0.
def whole(t,yaw,walk,d=14.,vx=0.,show=False):
    K=[]; own=N['_edge_fall'] if '_edge_fall' in N else None; global LOOK; keep=LOOK; bb=[]
    def LOOK(b,st,fl): bb[:]=[b]; K.append((*inside(b),b.y,math.degrees(b.pitch),math.degrees(b.roll),b.x-LIP,b.vx,'tip')); keep(b,st,fl)
    try: R,P_=run(t,'edge',d,yaw,walk,vx=vx)
    finally: LOOK=keep
    b=bb[0]
    if b.y<-5:
        b.is_falling=True
        for k in range(90):
            N['physics_frame']+=1; b.save_previous_state(); b.update_physics(DT)
            if NEW() and -20<b.y<3 and '_turn_about_weight' in N: N['_turn_about_weight'](b,N['_edge_look'](b),DT)
            if NEW() and -20<b.y<3: N['_edge_clear'](b,N['_edge_look'](b))
            K.append((*inside(b),b.y,math.degrees(b.pitch),math.degrees(b.roll),b.x-LIP,b.vx,'fall'))
            if b.y<-25: break
    if show:
        for q in K[-90::3]:
            if q[3]<.9: print('   y %6.1f pitch %5.0f roll %5.0f x %5.1f vx %4.1f | in the board: %3d voxels, %.1f in from the edge | under it %.1f | %s'%(q[3],q[4],q[5],q[6],q[7],q[0],q[1],q[2],q[8]))
    return K
if __name__=='__main__':
    if A[:1]==['show']: whole(A[1],float(A[2]),float(A[3]),show=True); sys.exit()
    print('voxel-steps in the board / most at once / deepest from its side / swings under it')
    for t in ('rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe'):
        o=[]
        for nm,yaw,w in(('forward',0.,1.),('backward',PI,-1.),('slanted',.8,1.)):
            K=whole(t,yaw,w); o.append('%s %4d / %3d / %4.1f / %4.1f'%(nm,sum(k[0] for k in K),max(k[0] for k in K),max(k[1] for k in K),max(k[2] for k in K)))
        print('  %-10s'%t,' | '.join(o))

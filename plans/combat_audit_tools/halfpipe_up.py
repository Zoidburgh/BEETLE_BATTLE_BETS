# Running up a wall with real drive + slope pull: does the beetle leave the ground? slope_speed.py pieces.
import sys; exec(open('plans/combat_audit_tools/slope_speed.py').read().split("if __name__")[0])
def drive(b,charge):
    if b.air_gap<=.5:
        q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
    d=(0. if b.airborne_h and b.air_gap>2.5 else 1.)*ns['_air_grip'](b); f=ns['MOVE_FORCE']*d*(1+charge); b.forward_bonus=charge; b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
def go(a,r,what,charge,n=130):
    b=new(0.,5.,r); b.slope_gx=b.slope_gz=0.; b.vx,b.vz=12*math.cos(r),12*math.sin(r); R=[]
    own=ns.get('_legs_on_slope'); past=False
    for s_ in range(n):
        if own: b._own_v0=(b.vx,b.vz)
        past=past or b.z>30.
        if not (past and what=='let go'): drive(b,charge)
        if past and what=='turn': b.rotation+=2.5*DT*(1 if r<1.6 else -1)
        if past and what=='wall': b.vx*=.0; b.vz*=.0; past=False; what='-'
        LEGS[0]=own
        if not step(b,0): break
        if s_>12: R.append((b.air_gap,b.feet_off,b.airborne_h))
    return max(q[0] for q in R),sum(q[0]>.15 for q in R),sum(q[1] for q in R),len(R)
LEGS=[None]
if __name__=='__main__':
    field(np.array(sn['terrain_height_grid']('halfpipe'),float)); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid']('halfpipe',extended=True),float)
    for ch in(0.,1.5):
        for what,r in(('straight',1.571),('diagonal',.9),('let go',1.571),('turn',1.3),('wall',1.571)):
            o=[]
            for k in(0.,1.): P['SLOPE_SPEED']=k; o.append(go('halfpipe',r,what,ch))
            print(f'  {"charge" if ch else "normal"} {what:9s} gap off the wall old {o[0][0]:.2f} new {o[1][0]:.2f} | steps off the wall {o[0][1]} -> {o[1][1]} | counted as launched {o[0][2]} -> {o[1][2]} of {o[1][3]}')

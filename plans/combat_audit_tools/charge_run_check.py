# The charge comes from running (_charge_run), slider CHARGE_RUN 0 (old) against 1: running up from a stand, hills, silk, ledges, a wall, shoving matches. Run from repo root.
exec(open('plans/combat_audit_tools/charge_ledge_check.py').read().split("def run(t,")[0])
import itertools
for k_,v_ in dict(MOVE_FORCE=120.,BACKWARD_MOVE_FORCE=85.,FRICTION=.88).items(): ns.setdefault(k_,v_)
T=('rhino','stag','hercules','scorpion','atlas','giraffe','bombardier','spider')
def new(t,x,rot,slot):
    b=mk(t,x,0.,rot,slot); b.y=float(Sm(b.x,0.))+.6; b.slope_gx=b.slope_gz=0.; b.no_floor_below=b.is_falling=False; b._walks=None; b.turn_input_rate=0.; b.knockback_timer=0.; b._h=0.; return b
def begin(B): ns['beetles']=B; ns['active_player_count']=len(B); ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; ns['pair_collision_last']={}
def drive(b,way,slow=1.):      # the hold + drive block of the main loop
    st=ST[b.horn_type_id]; full=max(.1,2*st['ramp_time']); b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*st['weight']; b._own_v0=(b.vx,b.vz); b.silk_speed_mult=slow
    if b.air_gap<=.5: ns['_weight_on_slope'](b,DT)
    on=not b.airborne_h; keep,mul=ns['_slope_momentum_step'](b,way>0,on,DT)
    if on: b._h=ns['_charge_run'](b,b._h,way,slow,DT) if way else 0.
    elif not keep: b._h=0.
    f=min(1.,b._h/full); b.forward_bonus=f*st['charge'] if way>0 else 0.; b.backward_bonus=f*.8 if way<0 else 0.; b.air_no_traction=not on and not keep; c,s=math.cos(b.rotation),math.sin(b.rotation); b._walks=(way*c,way*s) if way else None
    gg,dd=P['AIR_GRACE_LIFT'],P['AIR_DEAD_LIFT']; g=1. if on else max(0.,1-max(0.,b.air_gap-gg)/(dd-gg)); g*=ns['_air_grip'](b)*slow*st['accel']/st['weight']; k_=ns['_knock_tilt_frac'](b); g*=1-min(1.,max(0.,(k_-.2)/.8))
    F=way*g*(ns['MOVE_FORCE']*mul*(1+b.forward_bonus) if way>0 else ns['BACKWARD_MOVE_FORCE']*(1+b.backward_bonus)); b.apply_force(F*c,F*s,DT); return f
def step(b):
    b.update_physics(DT); ok=ground(b); b._vy_left=b.vy; return ok
def up_to(t,way=1,deg=0,slow=1.,sec=5.):     # from a stand: s to 95% of the charge, speed at the end
    H=np.repeat(((xs+60)*math.tan(math.radians(deg)))[:,None],128,1); ns['floor_height_np']=ns['floor_height_ext_np']=H; ns['TERRAIN_ON']=True; ns['simulation'].CURRENT_ARENA='slope_test'
    b=new(t,-55. if way>0 else 45.,0.,5) if not deg else new(t,-55.,0.,5); begin([b]); at=None; f=0
    for s in range(int(sec*60)):
        ns['physics_frame']+=1; f=drive(b,way,slow)
        if f>=.95 and at is None: at=s/60
        if not step(b) or not -60<b.x<55: b.x=-55.*way; b.y=float(Sm(b.x,0.))+(b._y_above_low if deg else .9)
    return '%s %.0f'%('%.1fs'%at if at is not None else 'no(%.0f%%)'%(f*100),math.hypot(b.vx,b.vz))
def ledge(t,h,deg):
    shape('up',h,math.tan(math.radians(deg))); b=new(t,-45.,0.,5); begin([b]); b._h=2*ST[TID[t]]['ramp_time']; lo=1.; v=99
    for s in range(300):
        ns['physics_frame']+=1; f=drive(b,1); lo=min(lo,f)
        if not step(b) or b.x>40: break
        if b.x>-12: v=min(v,b.vx)
    return '%3.0f%% %2.0f'%(lo*100,v)
def shove(a,c,ka,kc,sec=4.,gap=24.):     # a charges c (or both): charge of both 0.1/0.5/1/2/4 s after they touch, how far c is pushed
    board('flat'); B=[new(a,-gap,0.,5),new(c,gap if kc else 0.,PI,6)]; begin(B); hit=None; out=[]; x0=0
    for s in range(int((sec+4)*60)):
        ns['physics_frame']+=1; f=[drive(b,w) for b,w in zip(B,(ka,kc))]; off=[not step(b) for b in B]
        q=[(b.vx,b.vy,b.vz) for b in B]; ns['beetle_hit'](*B,P,None,None)
        if hit is None and q!=[(b.vx,b.vy,b.vz) for b in B]: hit=s; x0=B[1].x; out.append('hit %.0f:%.0f%%'%(f[0]*100,f[1]*100))
        if hit is not None and s-hit in(6,30,60,120,240): out.append('%.1fs %.0f:%.0f'%((s-hit)/60,f[0]*100,f[1]*100))
        if any(off): out.append('off at %.1fs'%((s-(hit or 0))/60)); break
        if hit is not None and s-hit>=sec*60: break
    return ' '.join(out)+' | pushed %.0f'%(x0 and (B[1].x-x0))
if __name__=='__main__':
    def two(f,*a):
        r=[]
        for k in(0.,1.): P['CHARGE_RUN']=k; r.append(f(*a))
        return ' -> '.join(r)
    print('FROM A STAND: time to full charge, speed. old -> new'); 
    for t in T: print(' %-10s flat %s | back %s | silk 0.4 %s | 30 deg up %s | 50 deg up %s'%(t,two(up_to,t),two(up_to,t,-1),two(up_to,t,1,0,.4),two(up_to,t,1,30),two(up_to,t,1,50)),flush=True)
    print('LEDGES at full charge: least charge, least speed'); 
    for t in T: print(' %-10s'%t,' | '.join('%g/%d %s'%(h,d,two(ledge,t,h,d)) for h,d in((2,45),(3,60),(6,60))),flush=True)
    print('SHOVING, both hold forward (charge left:right in %)')
    for a,c in(('rhino','rhino'),('hercules','hercules'),('rhino','hercules'),('atlas','rhino')):
        for k in(0.,1.): P['CHARGE_RUN']=k; print(' %-8s %-8s %s '%(a,c,('old','NEW')[int(k)]),shove(a,c,1,1),flush=True)
    print('ONE CHARGES, the other stands')
    for a,c in(('rhino','rhino'),('hercules','rhino'),('rhino','hercules')):
        for k in(0.,1.): P['CHARGE_RUN']=k; print(' %-8s %-8s %s '%(a,c,('old','NEW')[int(k)]),shove(a,c,1,0),flush=True)

# Does a full charge survive small ledges? Real support, drive, slope pull, _slope_momentum_step + the hold-time rule of the main loop. Run from repo root.
import sys; sys.argv=['x']
exec(open('plans/combat_audit_tools/slope_climb_check.py').read().split("if __name__=='__main__':\n    AN")[0])
_g0=ground
def ground(b):      # + what the horn and tip-over code read: the tilt followed so far and where it came from (left out, a nose-down beetle hung on its horn)
    b._slope_follow_prev=getattr(b,'_f',None) if b.on_ground else None; r=_g0(b)
    b._slope_follow_src=1; b._slope_follow_prev=(b.slope_pitch,b.slope_roll) if b.on_ground else None; return r
def shape(kind,h,m):
    x=xs-0.; r=h/m
    if kind=='down': H=np.clip(h-m*(x-0),0,h)
    elif kind=='up': H=np.clip(m*x,0,h)
    else: H=np.clip(np.minimum(m*x+0.,h*2+m*4-m*x),0,h)      # over a hump: up, 4 wide top, down
    H=np.repeat(H[:,None],128,1); ns['floor_height_np']=ns['floor_height_ext_np']=H; ns['TERRAIN_ON']=True; ns['simulation'].CURRENT_ARENA='slope_test'
def run(t,kind,h,deg,hit=None):
    shape(kind,h,math.tan(math.radians(deg))); st=ST[TID[t]]; b=mk(t,-45.,0.,0.,5); b.y=float(Sm(b.x,0.))+.6; b.slope_gx=b.slope_gz=0.; b.no_floor_below=b.is_falling=False; b._walks=None; b.turn_input_rate=0.; b.knockback_timer=0.; ramp=max(.1,2*st['ramp_time']); hold=ramp
    ns['beetles']=[b]; ns['active_player_count']=1; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; lost=None; air=0; gap=0.; v0=0; vmin=99
    for s in range(300):
        ns['physics_frame']+=1; b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*st['weight']; b._own_v0=(b.vx,b.vz)
        if b.air_gap<=.5: ns['_weight_on_slope'](b,DT)
        on=not b.airborne_h; keep,mul=ns['_slope_momentum_step'](b,True,on,DT)
        if not on and not keep:
            if lost is None and hold>0: lost=(b.x,b.air_gap,'feet_off' if b.feet_off else 'other',b.vy)
            hold=0.
        elif on: hold+=DT
        b.forward_bonus=min(st['charge'],hold/ramp*st['charge']); b.air_no_traction=not on and not keep; b._walks=(1.,0.)
        gg,dd=P['AIR_GRACE_LIFT'],P['AIR_DEAD_LIFT']; f=1. if on else max(0.,1-max(0.,b.air_gap-gg)/(dd-gg)); f*=ns['_air_grip'](b); b.apply_force(f*mul*MF*(1+b.forward_bonus)*st['accel']/st['weight'],0.,DT); b.update_physics(DT)
        if not ground(b): break
        b._vy_left=b.vy
        if hit and b.x>-20 and not getattr(b,'_was',0): b._was=1; hit(b)      # (something throws it, after the floor step like the game)
        air+=not on; gap=max(gap,b.air_gap)
        if -20<b.x<-14: v0=b.vx
        if b.x>-12: vmin=min(vmin,b.vx)
        if b.x>45: break
    return lost,air,gap,v0,vmin
def pop(v): return lambda b: setattr(b,'vy',b.vy+v)
def lift(v): return lambda b: setattr(b,'pending_lift',v*b.__dict__.get('_w',ST[TID[b.horn_type]]['weight']))
def shove(b): b.knockback_timer=.7; b.vx-=8.
def back(t,h,deg,kind='up'):     # BACKWARD over a ledge: the game's hold rule, backward charge full -> steps in the air without it, least grip in the air
    shape(kind,h,math.tan(math.radians(deg))); st=ST[TID[t]]; b=mk(t,-45.,0.,math.pi,5); b.y=float(Sm(b.x,0.))+.6; b.slope_gx=b.slope_gz=0.; b.no_floor_below=b.is_falling=False; b._walks=None; b.turn_input_rate=0.; b.knockback_timer=0.
    ns['beetles']=[b]; ns['active_player_count']=1; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; wiped=air=0; grip=1.
    for s in range(300):
        ns['physics_frame']+=1; b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*st['weight']; b._own_v0=(b.vx,b.vz)
        if b.air_gap<=.5: ns['_weight_on_slope'](b,DT)
        on=not b.airborne_h; keep,_=ns['_slope_momentum_step'](b,False,on,DT); air+=not on; wiped+=not on and not keep; g=ns['_air_grip'](b); grip=min(grip,g)
        b.backward_bonus=.8; b.air_no_traction=not on and not keep; b._walks=(1.,0.); b.apply_force(g*ns.get('BACKWARD_MOVE_FORCE',MF)*1.8*st['accel']/st['weight'],0.,DT); b.update_physics(DT)
        if not ground(b): break
        b._vy_left=b.vy
        if b.x>45: break
    return 'air %d wiped %d grip %.1f'%(air,wiped,grip)
if __name__=='__main__':
    L=((1,45),(2,45),(3,60),(4,30),(6,60),(6,68))
    for kind in('down','up','hump'):
        for t in ST_NAMES if 'ST_NAMES' in globals() else ('rhino','stag','hercules','atlas','giraffe','scorpion','bombardier','spider'):
            print('%-5s %-10s '%(kind,t)+' | '.join('%g/%d %s'%(h,d,(lambda r:('LOST gap %.1f'%r[0][1] if r[0] else 'kept')+' air %d least %.0f'%(r[1],r[4]))(run(t,kind,h,d))) for h,d in L),flush=True)
    print('THROWN (must be LOST), 1 high 30 deg:'); 
    for nm,f in(('hit up 15',pop(15.)),('hit up 25',pop(25.)),('slow lift 20',lift(20.)),('slow lift 30',lift(30.))):
        print('  %-13s'%nm,' '.join('%s %s'%(t,'LOST' if (r:=run(t,'up',1,30,f))[0] else 'KEPT (highest %.1f)'%r[2]) for t in('rhino','hercules','bombardier','spider')))
    print('shoved back, not up, then a ledge 3/60:',' '.join('%s %s'%(t,'LOST' if run(t,'up',3,60,shove)[0] else 'kept') for t in('rhino','hercules','bombardier','spider')))
    print('BACKWARD:'); [print('  %-4s %-10s'%(k,t),' | '.join('%g/%d %s'%(h,d,back(t,h,d,k)) for h,d in((1,45),(2,45),(6,60),(6,68))),flush=True) for k in('up','down') for t in('rhino','atlas','giraffe','bombardier','spider')]

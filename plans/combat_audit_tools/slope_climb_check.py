# How well does each beetle walk on slopes with the game's own drive, slope pull and claws? Speed after 2 s up / down / across an even slope, and does it get over a hill
# (12 high) from standing at its foot / with a run-up. These numbers feed the bots (_BOT_CLIMB in beetle_physics.py). Run from repo root.
import sys; sys.argv=['x']
exec(open('plans/combat_audit_tools/bot_duel_check.py').read().split("if __name__=='__main__'")[0])
def slope(m,top=None):
    h=np.repeat((m*(xs+20.))[:,None],128,1)
    if top: h=np.clip(h,0,top)
    ns['floor_height_np']=ns['floor_height_ext_np']=h; ns['TERRAIN_ON']=True; ns['simulation'].CURRENT_ARENA='slope_test'
def walk(t,m,yaw,x0=0.,sec=2.,top=None):
    slope(m,top); b=mk(t,x0,0.,yaw,5); b.y=float(Sm(b.x,b.z))+1.3; b.slope_gx=b.slope_gz=0.; b.no_floor_below=False; b.is_falling=False; b._walks=None; b.turn_input_rate=0.; q=b.x
    for _ in range(4):
        t_=TS(b)
        if t_: b.pitch,b.roll=math.atan(t_[1]),-math.atan(t_[2]); b.y+=.6-low(b)
    ns['beetles']=[b]; ns['active_player_count']=1; ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4; far=x0; V=[]
    for s in range(int(sec*60)):
        ns['physics_frame']+=1; b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b._own_v0=(b.vx,b.vz)
        if b.air_gap<=.5: ns['_weight_on_slope'](b,DT)
        keys(b,1 if s>10 else 0,0); b.rotation=yaw; b.update_physics(DT); px,pz=b.x,b.z
        if not ground(b): break
        far=max(far,b.x); V.append((b.x,b.z))
        if abs(b.x)>55 or abs(b.z)>55: break
        if top is None: V[-1]=(b.vx,b.vz)
    v=np.array(V[-30:]).mean(0); return (v[0] if yaw!=PI/2 else v[1]),v[0],far
if __name__=='__main__':
    AN=(0,10,20,30,35,40,45,50,55,60,68)
    for t in NAMES:
        up=[walk(t,math.tan(math.radians(a)),0.,-5.)[0] for a in AN]; dn=[-walk(t,math.tan(math.radians(a)),PI,20.)[0] for a in AN]; ac=[walk(t,math.tan(math.radians(a)),PI/2) for a in AN]
        print('%-10s wt %.2f deg '%(t,ST[TID[t]]['weight'])+' '.join('%4d'%a for a in AN)+'\n   up          '+' '.join('%4.1f'%v for v in up)+'\n   down        '+' '.join('%4.1f'%v for v in dn)+'\n   across      '+' '.join('%4.1f'%v[0] for v in ac)+'\n   slips down  '+' '.join('%4.1f'%-v[1] for v in ac))
        hill=lambda x0:' '.join('%4s'%('yes' if walk(t,math.tan(math.radians(a)),0.,x0,6.,12.)[2]>min(50,-20+12/math.tan(math.radians(a))+4) else 'NO') for a in AN[1:])
        print('   12 high: from its foot   '+hill(-34.)+'\n            with a run-up   '+hill(-50.),flush=True)

import sys; sys.path.insert(0,sys.argv[1]); from h import *
B=ns['Beetle']; P=ns['physics_params']; bc=ns['beetle_collision']
print("weights/stats 0:",ns['BEETLE_TYPE_STATS'][0])
def mk(x,z,r,c):
    b=B(x,z,r,c); b.horn_type='rhino'; b.horn_type_id=0; b.save_previous_state(); return b
def drawn(p,r,th,lx,lz,ly=0.0):
    # placement transform exactly as place_animated_beetle: yaw -> pitch about world z -> roll about world x
    tx=lx*math.cos(th)-lz*math.sin(th); tz=lx*math.sin(th)+lz*math.cos(th); ty=ly
    x2=tx*math.cos(p)-ty*math.sin(p); y2=tx*math.sin(p)+ty*math.cos(p)
    return y2*math.cos(r)-tz*math.sin(r)
def case(name,vic_rel_heading,setup,contact_local,dist=26,cy=6.0):
    print(f"\n== {name}")
    print(" victim faces | nose moves (deg/s-equiv)      | right side moves")
    for deg in range(0,360,45):
        th=math.radians(deg)       # victim heading
        for k in ('horn_cross_sign_prev','_pair_tip_blend'): ns[k].clear()
        v=mk(0,0,th,6)
        # attacker placed relative to victim, rotates with it
        ax,az,ah=setup
        a=mk(ax*math.cos(th)-az*math.sin(th), ax*math.sin(th)+az*math.cos(th), th+ah,5)
        name_fn(a,v)
        cx,cz=contact_local
        wx=cx*math.cos(th)-cz*math.sin(th); wz=cx*math.sin(th)+cz*math.cos(th)
        pack=[wx*20,cy*20,wz*20,20,1,1,0,0,1]
        bc(a,v,P,precomputed_collision=1,precomputed_pack=pack)
        p,r=v.pending_pitch,v.pending_roll
        e=1e-3
        nose=drawn(p*e,r*e,th,1,0)/e; side=drawn(p*e,r*e,th,0,1)/e
        d=math.degrees
        w=lambda q,u,dn: (u if q>0 else dn) if abs(q)>0.03*max(abs(nose),abs(side)) else '-'
        print(f"  {deg:4d}        | {d(nose):+8.0f} {w(nose,'NOSE UP','NOSE DOWN'):10s} | {d(side):+8.0f} {w(side,'right up','right DOWN')}")
def lift(a,v): a.horn_pitch_velocity=2.5
def ram(a,v): a.vx=15*math.cos(a.rotation); a.vz=15*math.sin(a.rotation)
name_fn=lift; case("LIFT: attacker head-on, horn under victim's nose, lifting",0,(26,0,math.pi),(12,0))
name_fn=ram;  case("RAM: attacker charges head-on, no lift",0,(26,0,math.pi),(12,0))
name_fn=lift; case("LIFT from victim's right side",0,(0,24,-math.pi/2),(0,6))

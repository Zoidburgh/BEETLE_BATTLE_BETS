# BALL BOWL: how high does each type climb the rim, do its leg tips get over the edge, does its weight keep ground under it?
import sys; exec(open('plans/combat_audit_tools/slope_speed.py').read().split("if __name__")[0])
A=sn['ARENAS']['ballbowl']; _S=ns['simulation']; _S.ARENAS=sn['ARENAS']; _S.CURRENT_ARENA='ballbowl'; ns.setdefault('edge_tip_cog_py',[(0.,0.,0.)]*4); _v,_px,_py=ns['generate_giraffe_weevil_neck'](12,5); ns.setdefault('beetle_geo',[dict(giraffe_pivot_x={None:float(_px)},giraffe_pivot_y={None:float(_py)})]*4)
def seen(b):      # the game measures its weight every step near an edge
    w=ns['_weight_from_middle'](b,b.rotation,b.pitch,b.roll); ns['edge_tip_cog_py'][0]=(b.x+w[0],b.z+w[2],1.)
G=np.array(sn['terrain_height_grid']('ballbowl'),float); field(G); ns['floor_height_ext_np']=np.array(sn['terrain_height_grid']('ballbowl',extended=True),float); ns['cog_floor_y']=[None]*4
def feet(b):
    cp,sp,cr,sr=math.cos(b.pitch),math.sin(b.pitch),math.cos(b.roll),math.sin(b.roll)
    return max(math.hypot(b.x+cp*(s[3]-b.x),b.z+sp*sr*(s[3]-b.x)+cr*(s[5]-b.z)) for s in ns['_leg_strut_capsules'](b))
def go(kind,way,charge,n=300):
    r=PIH=1.5708; b=new(0.,30.,r); b.horn_type=kind; b.horn_type_id=ns['HORN_TYPE_IDS'][kind]; b.slope_gx=b.slope_gz=0.; own=ns.get('_legs_on_slope'); R=[]; lost=0
    for s_ in range(n):
        if own: b._own_v0=(b.vx,b.vz)
        if way=='along' and b.z>50: b.rotation=min(b.rotation+.04,r+1.4)
        if b.air_gap<=.5:
            q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        f=ns['MOVE_FORCE']*(1+charge); b.forward_bonus=charge; b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        x0,y0,z0=b.x,b.y,b.z
        if not step(b,0): lost+=1; break
        ns['apply_bowl_slide'](b,P); seen(b)
        w=ns['_weight_over_feet'](b,b.x,b.z); lost+=ns['_cog_floor_height'](*w)<-100
        R.append((math.hypot(b.x,b.z),float(Sm(b.x,b.z)),feet(b)-A['r'],math.degrees(math.atan(math.hypot(b.slope_gx,b.slope_gz))),math.dist((x0,y0,z0),(b.x,b.y,b.z))))
    E=np.array(R[-100:]); return E[:,0].max(),E[:,1].max(),E[:,2].max(),E[:,3].max(),E[-60:,0].max()-E[-60:,0].min(),lost
if __name__=='__main__':
    for k in ns['HORN_TYPE_IDS']:
        for way in('straight','along'):
            for c in(0.,1.5):
                q=go(k,way,c); print(f"{k:10} {way:8} {'charge' if c else 'walk':6} middle at {q[0]:.1f} of 58, {q[1]:.1f} high | leg tips over the edge {q[2]:+.1f} | tilt {q[3]:.0f} deg | in-out wobble at the end {q[4]:.2f} | steps without ground under its weight {q[5]}")

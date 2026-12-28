# CROWD FLIP: one rhino flips another with two more standing close, who goes up? Run from repo root: ... crowd_flip_check.py (BP_SRC for before / after)
import sys,itertools
sys.argv=['x','out','rhino']
exec(open('plans/combat_audit_tools/eight_types_check.py',encoding='utf-8').read().split("if __name__=='__main__'")[0])
st=ST[NAMES.index('rhino')]
def fight(places,secs=1.6,drive=.6):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'):
        if k in ns: ns[k].clear()
    bs=[mk('rhino',x,z,r,5+i) for i,(x,z,r) in enumerate(places)]
    for b in bs: b.horn_pitch=REST[b.horn_type_id]
    ns['beetles']=bs; ns['active_player_count']=len(bs); ns['spray_aim']=[0.]*4; ns['spider_aim']=[0.]*4
    hi=[0.]*len(bs); up=[0.]*len(bs); ti=[0.]*len(bs); far=[0.]*len(bs); p0=[(b.x,b.z) for b in bs]; first=None
    for s in range(300):
        ns['physics_frame']+=1; a=bs[0]
        for b in bs: b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*st['weight']; b.turn_input_rate=0.; b.horn_engagement=getattr(b,'horn_engagement',0.)*.85; b.horn_pitch_velocity=b.horn_yaw_velocity=0.
        if not a.airborne_h and (first is None or s-first<20): f=MF*drive; a.apply_force(f*math.cos(a.rotation),f*math.sin(a.rotation),DT)
        if first is not None:
            sp=2.*st['tilt']*(1-min(a.horn_pitch_damping,P['HORN_DAMPING_CAP'])); ny=max(a.horn_pitch,min(math.radians(st['pitch_up']),a.horn_pitch+sp*DT))
            if ny-a.horn_pitch>.001: a.horn_pitch_velocity=sp
            a.horn_pitch=ny
        for b in bs: b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
        for i,j in itertools.combinations(range(len(bs)),2):
            if math.hypot(bs[i].x-bs[j].x,bs[i].z-bs[j].z)<52: ns['beetle_hit'](bs[i],bs[j],P,None,None)
        if first is None and (abs(bs[1].vx)+abs(bs[1].vz)+abs(bs[1].vy)>.5): first=s
        for i,b in enumerate(bs):
            hi[i]=max(hi[i],b.air_gap); up[i]=max(up[i],b.vy); far[i]=max(far[i],math.hypot(b.x-p0[i][0],b.z-p0[i][1])); ti[i]=max(ti[i],math.degrees(math.acos(max(-1,min(1,math.cos(b.pitch)*math.cos(b.roll))))))
        if first is not None and (s-first)*DT>secs: break
    return hi,up,ti,far
H=math.pi/2
cases={'one flip, side':[(-45,0,0),(0,0,H)],'one flip, behind':[(-45,0,0),(0,0,0)],'one flip, face':[(-45,0,0),(0,0,math.pi)]}
import random
for q in range(6):
    r=random.Random(q); cases['crowd %d'%q]=[(-45,0,0),(0,0,r.uniform(0,6.28)),(r.uniform(-6,14),r.uniform(20,27),r.uniform(0,6.28)),(r.uniform(-6,14),-r.uniform(20,27),r.uniform(0,6.28))]
tot=[0,0,0,0]
for n,pl in cases.items():
    hi,up,ti,far=fight(pl); f=lambda L:' '.join('%4.0f'%v for v in L)
    print('  %-17s high %-20s | up speed %-20s | tilt %-20s | moved %s'%(n,f(hi),f(up),f(ti),f(far)))

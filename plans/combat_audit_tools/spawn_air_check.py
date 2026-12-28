# CUSHION OF AIR under a beetle that comes back: how far does it move one that stands or walks there, by distance and facing? The nearest it leaves
# somebody, the farthest it carries anyone. Flat ground. Run from repo root: spawn_air_check.py [beetle ...]   (SPEED=, REACH=, FULL=, GRIP=, PUFF= to try)
import sys,os,textwrap; WHO_=sys.argv[1:] or ['rhino','hercules','spider']; sys.argv=['x','laser']
exec(open('plans/combat_audit_tools/hazard_check.py',encoding='utf-8').read().split("def run(")[0])
import copy; N['copy']=copy; N['assembly_spawn']=[None]*4; N['_spawn_ground']=lambda x,z:0.; N['hazard_targets']=lambda:N['beetles'][:]
E_=os.environ.get; a_=N['SPAWN_AIR']; N['SPAWN_AIR']=(float(E_('SPEED',a_[0])),float(E_('REACH',a_[1])),float(E_('FULL',a_[2]))); N['SPAWN_AIR_GRIP']=float(E_('GRIP',N['SPAWN_AIR_GRIP'])); N['SPAWN_AIR_PUFF']=(float(E_('PUFF',N['SPAWN_AIR_PUFF'][0])),N['SPAWN_AIR_PUFF'][1])
def solo(t,d,f,walk=0.,h=0.,vx=0.,secs=2.5,off=0.):
    """t stands d away facing f; walk: 1 = pushes on forward all the time; h: is in the air at first; -> numbers. The one that comes back is only a falling point here."""
    me=beetle('rhino',0.,0.,0.); me.color=5; v=beetle(t,d,off,f); N['beetles']=[me,v]; N['active_player_count']=2
    for k,q in dict(assembling=[True]+[False]*3,hovering=[False]*4,downwash_active=[False]*4,downwash_x=[0.]*4,downwash_z=[0.]*4,downwash_strength=[0.]*4,downwash_dust_timer=[0.]*4,downwash_fade_timer=[0.]*4,spawn_wind=[None]*4).items(): N[k]=q
    N['_wind_starts'](0,0.,0.); o=dict(top=0.,tilt=0.,high=0.,far=0.); n0=-int(N['SPAWN_WIND_LEAD']/DT); my=16.5; vy=0.
    if h: v.y=1.+h; v.on_ground=False; v.airborne_h=True; v.air_gap=h
    for k in range(n0,int(secs/DT)):
        N['physics_frame']+=1
        if k==0: N['assembling'][0]=False
        if k>=0 and my>1.: vy-=P['GRAVITY']*DT; my+=vy*DT
        me.x,me.z,me.y,me.vy,me.on_ground=0.,0.,max(1.,my),(vy if my>1. else 0.),my<=1.
        v.save_previous_state(); v.moment_of_inertia=v.pitch_inertia=v.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[v.horn_type_id]['weight']; v.turn_input_rate=0.
        if walk and not v.airborne_h: w=walk*120*ST[v.horn_type_id]['accel']/ST[v.horn_type_id]['weight']; v.apply_force(w*math.cos(v.rotation),w*math.sin(v.rotation),DT)
        v.rotation+=v.angular_velocity*DT; v.update_physics(DT); floorstep(v)
        if N['downwash_active'][0]:
            w=N['_spawn_air_step'](0,DT)
            if w>0: N['_spawn_air_push'](0,w,DT,P)
        if my<=1. and 'land' not in o: o['land']=k*DT; o['gap']=math.hypot(v.x,v.z); q=N['_placed_voxels'](v); o['bit']=float(np.hypot(q[:,0],q[:,2]).min())
        o['top']=max(o['top'],math.hypot(v.vx,v.vz)); o['tilt']=max(o['tilt'],math.degrees(math.hypot(v.pitch,v.roll))); o['high']=max(o['high'],v.air_gap-.5); o['far']=max(o['far'],math.hypot(v.x,v.z))
    o['end']=math.hypot(v.x,v.z); o['side']=v.z; o['along']=v.x; return o
def table(lab,t,ds,fs,**k):
    q=[[solo(t,d,f,**k) for f in fs] for d in ds]; g=lambda n:' '.join('%4.0f-%3.0f'%(min(x[n] for x in r),max(x[n] for x in r)) for r in q)
    print('%-18s from      %s'%(lab+' '+t,' '.join('%8.0f'%d for d in ds)))
    for n,w in(('gap','at touchdown'),('far','farthest'),('top','speed'),('tilt','tilt'),('high','high')): print('     %-14s      %s'%(w,g(n)),flush=True)
if __name__=='__main__':
    print('air',N['SPAWN_AIR'],'grip',N['SPAWN_AIR_GRIP'],'puff',N['SPAWN_AIR_PUFF'])
    for t in WHO_: table('stands',t,(0.,3.,6.,10.,14.),(0.,1.1,2.1,3.1))
    print('on a path along x, facing along it: where its middle ends sideways (half width of the narrow boards: 5 to 8)')
    for d in(4.,8.,12.): print('     %2.0f along, 0 / 1 / 2 / 4 off the middle: '%d,' '.join('%5.1f'%solo(WHO_[0],d,0.,off=q)['side'] for q in(0.,1.,2.,4.)))
    table('walks in',WHO_[0],(20.,),(3.14,2.9),walk=1.); table('in the air',WHO_[0],(3.,8.),(0.,1.6,3.1),h=10.)

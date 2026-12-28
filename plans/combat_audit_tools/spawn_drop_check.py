# RESPAWN DROP next to / onto a standing beetle: real wind + pin + hits. Does the dropping one go up again? BP_SRC=<source> to compare, PIN=1 = held on the spot as it once was. Run from repo root.
import sys,re,textwrap,os; ARGS=sys.argv[1:]; sys.argv=['x','rhino']
exec(open('plans/combat_audit_tools/hit_grid.py').read().split("if __name__=='__main__'")[0])
ns.setdefault('network_manager',None); P['HIT_SYSTEM']=1
S=open(os.environ.get('BP_SRC','beetle_physics.py'),encoding='utf-8').read()
i=S.index("        def _downwash_push_others(slot, strength):"); f=textwrap.dedent(S[i:S.index("        # ANCHORED DESCENT pin",i)])
for l in re.findall(r"^(?:DOWNWASH_|SPAWN_WIND|SPAWN_AIR|ROTOR_DUST|DROP_ASIDE)\w* = [\d.(), ]+",S,re.M): exec(l,ns)
ns['physics_params']=P; import copy; ns['copy']=copy; ns.setdefault('spawn_rise',[0.]*4); ns.setdefault('spawn_under',[None]*4); exec(f,ns); ns['downwash_x']=[0.]*4; ns['downwash_z']=[0.]*4; N=ns
i=S.index("                    _anc_i = drop_anchor[_bi] is not None"); PAIR=textwrap.dedent(S[i:S.index("                    _pair_hist = collision_stats",i)])
PAIR=compile(PAIR,'pair','exec'); N['_new_rule_for']=lambda t,h:True; N['_spawn_ground']=lambda x,z:0.; N['hazard_targets']=lambda:N['beetles'][:]; N['_spawn_air_show']=lambda *a:None; N['assembly_spawn']=[None]*4; N['_floor_there']=lambda x,z,immune=False:np.ones(len(x),bool)
def drop(tt,tv,d,ang,face,walk=0.,secs=1.6,show=False):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs','_pair_tip_blend','horn_cross_fire_frame'):
        if k in N: N[k].clear()
    a=mk(tt,0.,0.,0.,5); v=mk(tv,d*math.cos(ang),d*math.sin(ang),face,6); a.y=16.5; a.on_ground=False; a.airborne_h=True; a.air_gap=99.
    N['downwash_x'][0]=N['downwash_z'][0]=0.; N['beetles']=[a,v]; N['assembling']=[True]+[False]*3; N['downwash_active']=[False]*4; N['downwash_fade_timer']=[0.]*4; N['downwash_dust_timer']=[0.]*4; N['downwash_strength']=[0.]*4; N['spawn_wind']=[[0.,0.,0.] for _ in range(4)]; N['_wind_starts'](0,0.,0.); N['active_player_count']=2; N['drop_anchor']=[None]*4; N['hovering']=[False]*4; LEAD=N.get('SPAWN_WIND_LEAD',0.); fade=0.; act=True; r=dict(tilt=0.,up=0.,ups=0,land=None,vhi=0.,vtilt=0.,vmove=0.,touch=0,why='',side=0.); low=a.y; x0,z0=v.x,v.z; first=None; tr=[]
    for s in range(-int(round(LEAD/DT)),int(secs/DT)):
        N['physics_frame']+=1
        if s==0: N['assembling'][0]=False; a.x=a.z=a.vx=a.vz=a.vy=0.; a.y=16.5+N['spawn_rise'][0]; a.on_ground=False; a.airborne_h=True; a.air_gap=99.; N['drop_anchor'][0]=(0.,0.) if 'PIN' in os.environ else None; r['clear']=float(np.hypot(*(N['_placed_voxels'](v)[:,[0,2]].T)).min())
        N['respawn_timers']=[max(0.,-s*DT)]+[0.]*3
        if s<0: a.y=900.; a.x=500.; a.vy=0.
        for q in(a,v): q.save_previous_state(); q.moment_of_inertia=q.pitch_inertia=q.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[q.horn_type_id]['weight']; q.turn_input_rate=0.
        if walk and not v.airborne_h: w=walk*120*ST[v.horn_type_id]['accel']/ST[v.horn_type_id]['weight']; v.apply_force(w*math.cos(v.rotation),w*math.sin(v.rotation),DT)
        for q in((a,v) if s>=0 else (v,)): q.rotation+=q.angular_velocity*DT; q.update_physics(DT); floorstep(q)
        if s<0: w=N['_spawn_air_step'](0,DT); N['_spawn_air_push'](0,w,DT,P); r['vtilt']=max(r['vtilt'],math.degrees(math.hypot(v.pitch,v.roll))); r['vsp']=max(r.get('vsp',0.),math.hypot(v.vx,v.vz)); continue
        an=N['drop_anchor']
        if an[0] is not None:
            if a.on_ground: an[0]=None
            else: a.x,a.z=an[0]; a.vx=a.vz=0.
        if N['downwash_active'][0]:
            w=N['_spawn_air_step'](0,DT); r['gap2']=float(np.hypot(v.x-a.x,v.z-a.z)) if w>1.5 and 'gap2' not in r else r.get('gap2',0.)
            if w>0: N['_spawn_air_push'](0,w,DT,P)
            r['vsp2']=max(r.get('vsp2',0.),math.hypot(v.vx,v.vz))
        y1=a.y; pk,sf,o=con(a,v); g=dict(N); vy0=a.vy
        N.update(_bi=0,_bj=1,_pi=0,_new_hits=True,_pair_results=[1 if pk is not None and len(pk) else 0],_cluster_np=[pk] if pk is not None and len(pk) else None,_surface_np=[sf] if sf is not None and len(sf) else None)
        exec(PAIR,N)
        r['touch']+=a.vy!=vy0 or a.y!=y1
        if first is None and (a.vy!=vy0 or a.y!=y1): first=s; r['why']='speed %.0f -> %.0f, lifted %.1f, pinned %s'%(vy0,a.vy,a.y-y1,N['drop_anchor'][0] is not None)
        r['tilt']=max(r['tilt'],math.degrees(math.hypot(a.pitch,a.roll))); low=min(low,a.y); r['up']=max(r['up'],a.y-low); r['vhi']=max(r['vhi'],v.air_gap-.5); r['vtilt']=max(r['vtilt'],math.degrees(math.hypot(v.pitch,v.roll))); r['side']=max(r['side'],math.hypot(a.x,a.z))
        if r['land'] is None and a.on_ground and a.air_gap<=1.: r['land']=s*DT
        tr.append((s,round(a.y,1),round(a.vy),round(math.hypot(v.x,v.z),1)))
    r['vmove']=math.hypot(v.x-x0,v.z-z0); r['turn']=abs(math.degrees(v.rotation-face))
    if show: print(tr[::4])
    return r
if __name__=='__main__':
    if ARGS: N['SPAWN_AIR']=tuple(float(q) for q in ARGS[0].split(',')); print('SPAWN_AIR',N['SPAWN_AIR'])
    q0=drop('rhino','rhino',40.,0.,0.); print('nobody near: lands after %.2f s, goes up again %.1f'%(q0['land'] or 9,q0['up']))
    for d in(0.,6.,12.):
        q=[drop(t,v,d,an,fc) for t,v in(('rhino','rhino'),('stag','hercules')) for an in((0.,2.) if d else(0.,)) for fc in(.3,1.9)]
        g=lambda k:np.array([x[k] if x[k] is not None else 9. for x in q],float)
        print('gap at drop start %.0f |'%np.median(g('clear')),'standing %2.0f away, %2d drops: touches %2d | goes UP again: %2d times, usual %.1f most %.1f | lands after usual %.2f worst %.2f s, slides %.0f, tips %.0f | other: pushed %.0f, up %.1f, tilt %.0f, turned %.0f, speed before the drop %.0f, after %.0f'%(d,len(q),(g('touch')>0).sum(),(g('up')>1).sum(),np.median(g('up')),g('up').max(),np.median(g('land')),g('land').max(),np.median(g('side')),g('tilt').max(),np.median(g('vmove')),g('vhi').max(),g('vtilt').max(),np.median(g('turn')),np.median(g('vsp')),np.median(g('vsp2'))))
        for x in sorted(q,key=lambda x:-x['up'])[:2]: print('      first touch:',x['why'],'| up %.1f'%x['up'])

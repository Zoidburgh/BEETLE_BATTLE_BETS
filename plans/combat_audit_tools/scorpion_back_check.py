# ON THE SCORPION BACK, next to the tail (user 2026-12-26). Run from repo root: python plans/combat_audit_tools/scorpion_back_check.py
# a rhino / stag on the scorpion's back, walking about up there: does it jump, is it in the tail?
src=open('plans/combat_audit_tools/hit_clip_where.py').read().split("LOG=[]; bh=ns")[0]
import sys; sys.argv=['x','1','1']; exec(src)
P['HIT_SYSTEM']=1; ns.setdefault('drop_anchor',[None]*4); ns.setdefault('network_manager',None)
TYPE=ns['HORN_TYPE_IDS']
CL=[]
def run(top,yaw,face,x0,walk,strike,n=150):
    for k in('horn_cross_sign_prev','horn_cross_prev_segs'): 
        if k in ns: ns[k].clear()
    a=mk('scorpion',0,0,0.,5); a.y=1.; v=mk(top,x0*math.cos(0),0.,face,6); v.y=22. if x0<-8 else 14.; v.on_ground=False; v.airborne_h=True; v.air_gap=9.
    ns['beetles']=[a,v]; ns['active_player_count']=2; J=[]; IN=[]; on=0; W=[]
    for s in range(n):
        ns['physics_frame']+=1
        for b in(a,v):
            b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']
        a.turn_input_rate=yaw; a.rotation+=yaw*DT; v.turn_input_rate=0.
        if walk and (v.on_back_frame if hasattr(v,'on_back_frame') else -99)>ns['physics_frame']-6: f=MF*walk; v.apply_force(f*math.cos(v.rotation),f*math.sin(v.rotation),DT)
        for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b)
        p0=np.array((v.x,v.y,v.z)); r=con(a,v)
        ns['beetle_hit'](a,v,P,r[0],r[1]); d=np.array((v.x,v.y,v.z))-p0; q_=ns['_drawn_touch'](a,v); onb=ns['_on_a_back'](v)
        if onb: on+=1; IN.append(q_ is not None and q_[0][7]>.3); CL.append(IN[-1]); J.append(np.linalg.norm(d)); W.append((round(float(np.linalg.norm(d)),1),np.round(d,1).tolist(),s))
        elif on>20: break
    return on,J,W
if __name__=='__main__':
    for top in('rhino','stag','hercules'):
        CL.clear(); A=[];o=0;big=[]
        for yaw in(0.,1.5):
            for face in(0.,PI):
                for x0 in(-3.,-9.):
                    for walk in(0.,.6):
                        on,J,W=run(top,yaw,face,x0,walk,0); o+=on; A+=J; big+=[w for w in W if w[0]>1.]
        A=np.array(A or [0]); big.sort(key=lambda w:-w[0])
        print(top,'still inside after the step %.1f%%'%(100*np.mean(CL or [0])),'steps on the back',o,'| moved by push-apart: over 1 voxel %d, over 2 %d, most %.1f'%((A>1).sum(),(A>2).sum(),A.max()),'| biggest',big[:5],flush=True)

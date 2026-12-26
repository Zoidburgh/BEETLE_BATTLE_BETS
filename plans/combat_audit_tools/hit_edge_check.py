# HITS AT A BOARD EDGE (board = x < LIP). 1. feet: what is held up with an end over the lip. 2. shove someone standing d voxels from the lip: does it go over, how soon, how much of that by the push-apart alone.
# Falling itself (edge tipping) is not simulated: "over" = its weight has no board left. Run from repo root: python plans/combat_audit_tools/hit_edge_check.py   (BP_SRC=other file to compare)
import sys; sys.argv=['x','6']; exec(open('plans/combat_audit_tools/hit_clip_where.py').read().split("if __name__=='__main__'")[0])
LIP=20.; F=np.zeros((128,128),np.float32); F[int(LIP+64):]=-1000.; ns['floor_height_np']=F; new='_footing' in ns
def cog(b): return ns['_cog_floor_height'](b.x+ns['_body_spread'](b)[0]*math.cos(b.rotation),b.z+ns['_body_spread'](b)[0]*math.sin(b.rotation))>-100
if new:
    for x in(5.,14.,18.,20.,22.,26.): b=mk('rhino',x,0.,0.,6); h,f=ns['_footing'](b); print(f'rhino nose to the edge, center {LIP-x:+.0f} from the lip: {100*h:.0f}% of stance on board, stands on',[(round(p),round(q)) for p,q in f])
print('press DOWN / lift UP (10 u/s of hit) 8 ahead of the center: nose turn rate, up speed')
for x in(0.,18.):
    b=mk('rhino',x,0.,0.,6); q=ns['_hit_side'](b,1.,x+8,1.,0.); print(f'  center {LIP-x:.0f} from lip:',*['%s nose %+.2f up %+.1f |'%(n,*[ns['_hit_answer'](q,0,j,0,1.,1.)[i] for i in(4,1)]) for n,j in(('down',-10.),('up',10.))])
for t in('rhino','hercules'):
    for face in(PI,0.,1.57):
        R=[]
        for d in(4.,8.,14.):
            for run in(24.,34.):
                v=mk('rhino',LIP-d,1.,face,6); a=mk(t,LIP-d-run,0.,0.,5); ns['beetles']=[a,v]; ns['active_player_count']=2; m=dict(next=10**9,aim=0.,back=False,up=0,yaw=0,hold=0.); tc=False; slide=0.; over=None; ns['horn_cross_sign_prev'].clear()
                for s in range(150):
                    ns['physics_frame']+=1
                    for b in(a,v): b.save_previous_state(); b.moment_of_inertia=b.pitch_inertia=b.roll_inertia=P['MOMENT_OF_INERTIA_FACTOR']*16*ST[b.horn_type_id]['weight']; b.turn_input_rate=0.
                    drive(a,v,m,random.Random(s),s,tc,False)
                    for b in(a,v): b.rotation+=b.angular_velocity*DT; b.update_physics(DT); floorstep(b); b.in_horn_collision=False
                    pk,sf,ov=con(a,v); tc=pk is not None; was=cog(v); x0=v.x; bh(a,v,P,pk,sf); slide+=max(0.,v.x-x0)
                    if not cog(v): over=(s,was); break
                    if not cog(a): over=(s,'attacker'); break
                R.append('-' if over is None else 'YOU' if over[1]=='attacker' else f'{over[0]*DT:.1f}s'+('*' if over[1] else '')+f'/{slide:.1f}')
        print(f'{t:9} charges a rhino facing {math.degrees(face):.0f}, 4 / 8 / 14 from lip (short, long run): over after / of it voxels by push-apart (* = the push-apart itself took it over):',R,flush=True)

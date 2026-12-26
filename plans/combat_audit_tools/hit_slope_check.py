# HITS ON SLOPES. The same hit on level ground and on the same ground TURNED (15 / 30 / 45 deg, up / down / across) must give the same result, measured in the slope's own directions.
# Run from repo root: python plans/combat_audit_tools/hit_slope_check.py   (BP_SRC=other file to compare)
import sys; sys.argv=['x','6']; exec(open('plans/combat_audit_tools/hit_clip_where.py').read().split("if __name__=='__main__'")[0])
def frame(gx,gz):
    p,q=math.atan(gx),-math.atan(gz); cp,sp,cr,sr=math.cos(p),math.sin(p),math.cos(q),math.sin(q); return np.array(((cp,sp*cr,sp*sr),(-sp,cp*cr,cp*sr),(0,-sr,cr))),p,q
def one(gx,gz,a0,face,kind,off):
    M,p,q=frame(gx,gz); a=mk('rhino',0.,0.,a0,5); f=np.array((math.cos(a0),0,math.sin(a0))); side=np.array((-f[2],0,f[0])); v=mk('rhino',0.,0.,a0+face,6)
    rel=f*21.+side*off; w=M.T@rel; v.x,v.y,v.z=w[0],1+w[1],w[2]
    for b in(a,v): b.pitch,b.roll=p,q; b.slope_pitch,b.slope_roll,b.slope_gx,b.slope_gz=p,q,gx,gz; b.on_ground=True; b.airborne_h=False; b.air_gap=.5; b.vy=0.; b.ground_vy=0.
    sp=f*15. if kind=='charge' else f*3.; w=M.T@sp; a.vx,a.vy,a.vz=w; a.ground_vy=w[1]
    if kind=='turn': a.turn_input_rate=4.
    if kind=='lift': a.horn_pitch=-.1; a.horn_pitch_velocity=4.
    ns['beetles']=[a,v]; ns['active_player_count']=2; ns['horn_cross_sign_prev'].clear()
    A,V=PV(a,True),PV(v,True); d=((A[:,None]-V[None])**2).sum(2)
    k=0
    while d.min()>1.3 and k<60: v.x-=.25*(M.T@f)[0]; v.y-=.25*(M.T@f)[1]; v.z-=.25*(M.T@f)[2]; V=PV(v,True); d=((A[:,None]-V[None])**2).sum(2); k+=1
    i,j=np.unravel_index(d.argmin(),d.shape); cp=(A[i]+V[j])/2; n=A[((A-cp)**2).sum(1)<16].mean(0)-V[((V-cp)**2).sum(1)<16].mean(0); pk=np.zeros(9,np.float32); pk[8]=1.
    y0=[np.array((b.x,b.y,b.z)) for b in(a,v)]; v0=[np.array((b.vx,b.vy,b.vz)) for b in(a,v)]
    bh(a,v,P,pk,np.array([*cp,3.,*n,.1])); o=[]
    for b,u in((a,v0[0]),(v,v0[1])): o+=list(M@(np.array((b.vx,b.vy,b.vz))-u))
    c,s=math.cos(a0),math.sin(a0); loc=lambda x:(x[0]*c+x[2]*s,x[1],x[2]*c-x[0]*s)
    return np.array([*loc(o[:3]),*loc(o[3:]),v.angular_velocity,math.hypot(v.pitch_velocity,v.roll_velocity)])
print('columns: you forward / off the ground / sideways | them forward / off the ground / sideways | their turn, tip rate')
for kind,OFF in(('charge',0.),('turn',3.),('lift',3.)):
    ref=np.mean([one(0.,0.,h,PI,kind,OFF) for h in(0.,PI/2,PI)],0); print(f'{kind:7} level        ',np.round(ref,1))
    for deg in(15,30,45):
        for nm,h in(('uphill',0.),('downhill',PI),('across',PI/2)):
            print(f'{"":7} {deg} {nm:9} ',np.round(one(math.tan(math.radians(deg)),0.,h,PI,kind,OFF),1))

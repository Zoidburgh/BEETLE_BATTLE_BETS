# BALL BOWL: held at the rim (driving straight up / slanted), does the beetle pulse? Real slope block incl. horn. args: [trace type angle charge]
import sys
ARG=sys.argv[1:]; _s=open('plans/combat_audit_tools/run_up_wall.py').read(); sys.argv=['x','1','ballbowl']
exec(_s.split("\nty={")[0].replace("('rhino','hercules','stag')","('rhino','stag','hercules','scorpion','atlas','bombardier','spider','giraffe')"))
_S=ns['simulation']; _S.ARENAS=sn['ARENAS']; _S.CURRENT_ARENA='ballbowl'; ns.setdefault('edge_tip_cog_py',[(0.,0.,0.)]*4); _v,_px,_py=ns['generate_giraffe_weevil_neck'](12,5); ns.setdefault('beetle_geo',[dict(giraffe_pivot_x={None:float(_px)},giraffe_pivot_y={None:float(_py)})]*4)
def seen(b):      # the game measures its weight every step near an edge
    w=ns['_weight_from_middle'](b,b.rotation,b.pitch,b.roll); ns['edge_tip_cog_py'][0]=(b.x+w[0],b.z+w[2],1.)
_r=np.hypot(*np.meshgrid(np.arange(128)-64.,np.arange(128)-64.,indexing='ij')); E0=ns['floor_height_ext_np']; EL=E0.copy()
for i in range(128):
    for k in range(128):
        if _r[i,k]>56.5 and ns['floor_height_np'][i,k]<-500: EL[i,k]=ns['_foot_ground'](i-63.5,k-63.5)
RIM=1
def clear(b,X):
    c,s=math.cos(b.rotation),math.sin(b.rotation); x,z,y=X[:,0]*c-X[:,2]*s,X[:,0]*s+X[:,2]*c,X[:,1]; c,s=math.cos(b.pitch),math.sin(b.pitch); x,y=x*c-y*s,x*s+y*c; c,s=math.cos(b.roll),math.sin(b.roll); y,z=y*c-z*s,y*s+z*c
    px,pz=b.x+x,b.z+z; fx,fz=px+63.5,pz+63.5; i0=np.clip(np.floor(fx).astype(int),0,126); k0=np.clip(np.floor(fz).astype(int),0,126); tx,tz=fx-i0,fz-k0; M=ns['floor_height_np']; E=EL if RIM else ns['floor_height_ext_np']
    h=(E[i0,k0]*(1-tx)+E[i0+1,k0]*tx)*(1-tz)+(E[i0,k0+1]*(1-tx)+E[i0+1,k0+1]*tx)*tz; ok=M[np.clip(np.rint(fx).astype(int),0,127),np.clip(np.rint(fz).astype(int),0,127)]>-500
    if RIM: ok|=np.hypot(px,pz)>57
    return float((b.y+y-h)[ok].min()) if ok.any() else 99.
def go(t,a,ch,n=420):
    w=1.5708+(.75 if a else 0.); b=ns['Beetle'](44*math.cos(w),44*math.sin(w),w-a,5); b.horn_type=t; b.horn_type_id=ns['HORN_TYPE_IDS'][t]; b.y=float(Sm(b.x,b.z))+1.; b.on_ground=True; b.active=True; st=ns['BEETLE_TYPE_STATS'][b.horn_type_id]; acc=st['accel']/st['weight']; R=[]
    for s in range(n):
        b._own_v0=(b.vx,b.vz); b.forward_bonus=ch
        b.rotation=math.atan2(b.z,b.x)-a      # keeps facing the rim at the same slant
        f=ns['MOVE_FORCE']*acc*(1+ch)*(0. if b.airborne_h else 1.)*ns['_air_grip'](b); b.apply_force(math.cos(b.rotation)*f,math.sin(b.rotation)*f,DT)
        ns['physics_frame']=ns.get('physics_frame',0)+1; b.update_physics(DT); ns['apply_bowl_slide'](b,P); seen(b)
        ns.update(_tb=b,slot=0,floor_y_by_slot=[0.]*4); exec(BL,ns); fy=ns['floor_y_by_slot'][0]
        sf=b._slope_follow_prev; hit=math.hypot(b.pitch-sf[0],b.roll-sf[1]) if sf else 0.; body,horn=clear(b,G[t][0]),clear(b,G[t][1]); low=min(body,horn) if hit>CAP else body
        b._y_above_low=b.y-(fy+low); b.air_gap=max(0.,low-.5); gr=ns['_ground_rise']; b.ground_vy=gr(b) if b.air_gap<=1. else 0.; ns['_update_feet_off'](b,True)
        if b.air_gap<=.5: q=P['SLOPE_GRAVITY']*P['GRAVITY']*DT; b.vx-=b.slope_gx*q; b.vz-=b.slope_gz*q
        if low<.5: b.y+=min(.5-low,1.2); b.vy=max(b.vy,gr(b))
        b.airborne_h=(b.air_gap>.8) if b.airborne_h else b.air_gap>1.2
        up=(math.sin(b.pitch)*math.cos(b.rotation)-math.cos(b.pitch)*math.sin(b.roll)*math.sin(b.rotation))
        R.append((math.hypot(b.x,b.z),b.y,math.degrees(b.pitch),math.degrees(b.roll),getattr(b,'_ts_real',0),ns['_over_the_lip'](b),math.degrees(math.hypot(*getattr(b,'_rear_off',(0,0)))),math.degrees(math.asin(max(-1,min(1,up)))),b.air_gap,b.z))
        if s>60 and (b.z<34 or (a and b.x>30)): break      # plain rim only, goals are another story
    return np.array(R,float)
if __name__=='__main__':
    if ARG and ARG[0]=='trace':
        for q in go(ARG[1],float(ARG[2]),float(ARG[3]))[-40:]: print('r %.2f y %.2f pitch %.1f roll %.1f feet on floor %d over %.2f rear-up %.1f nose-up %.1f gap %.2f z %.0f'%tuple(q), )
        sys.exit()
    new=ns['_foot_ground']
    def pulses(v,big):          # times it turns back by more than `big`
        n=0; lo=hi=v[0]; up=None
        for q in v:
            lo,hi=min(lo,q),max(hi,q)
            if up is not True and q-lo>big: n+=up is False; up=True; hi=q
            if up is not False and hi-q>big: n+=up is True; up=False; lo=q
        return n
    for t in ns['HORN_TYPE_IDS']:
        for a in(0.,.3,.6,1.):
            for ch in(0.,1.5):
                o=[]
                for f in(1,):
                    globals()['RIM']=f; E=go(t,a,ch); k=np.where(E[:,0]>53)[0]; E=E[k[0]+10:] if len(k) else E[-1:]; d=np.abs(np.diff(E,axis=0)) if len(E)>1 else np.zeros((1,10)); s=max(len(E),1)/60.
                    o.append(f"{pulses(E[:,7],1.5)/s:4.1f} nose pulses/s, {pulses(E[:,1],.4)/s:4.1f} height/s, biggest nose step {d[:,7].max():4.1f} ({s:.1f}s)")
                print(f"{t:10} slant {a} {'charge' if ch else 'walk':6} NEW {o[0]}")

"""Measure a 20-second closed-loop walking trial at 1 kHz. Run with --help for inputs."""
from pathlib import Path
import sys, json, csv, numpy as np, argparse, mujoco as mj,hashlib
from types import SimpleNamespace
here=Path(__file__).resolve().parent
args=argparse.ArgumentParser(description=__doc__)
args.add_argument('--xml',type=Path,required=True)
args.add_argument('--profile',type=Path,required=True)
args.add_argument('--policy-dir',type=Path,help='Location of feedback.py. Defaults to the directory containing the XML.')
args.add_argument('--trace',type=Path,help='Optional matching NPZ with torque and requested keys.')
args.add_argument('--name',default='P2')
args.add_argument('--output',type=Path,default=here)
a=args.parse_args()
O=a.output
O.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str((a.policy_dir or a.xml.parent).resolve()))
from feedback import TrimPolicy
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def initial():
    m=mj.MjModel.from_xml_path(str(a.xml))
    d=mj.MjData(m)
    assert m.jnt_type[0]==mj.mjtJoint.mjJNT_FREE and not m.neq and not m.nmocap
    assert m.nu==15 and [m.actuator(k).name for k in [4,14]]==['left_ankle','right_ankle']
    for i in range(m.ngeom):
        if '_sole_'in m.geom(i).name:assert abs(m.geom_solref[i,0]-.002)<1e-9
    p=TrimPolicy(m,a.profile)
    p.pitch_trim=json.loads(a.profile.read_text()).get('pitch_trim',12.7)
    mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d);p.reset(d)
    foot={i:j for i in range(m.ngeom)for j,s in enumerate(('left','right')) if m.geom(i).name.startswith(s+'_sole_') or m.geom(i).name==s+'_foot_shell'}
    return SimpleNamespace(model=m,data=d,r=p,ground=m.geom('ground').id,site_ids=[m.site(s+'_sole').id for s in ('left','right')],foot=foot,spatial=np.empty((2,6)))

names='P_Nm D_Nm tau_Nm omega_rad_s Fx_N Fy_N Fz_N Fz_x_Nm foot_normal_Nm foot_shear_Nm worldY_Nm v_normal_Fz_W slip_Fz_W qfrc_constraint_Nm commanded_rad'.split()

def replay():
    e=initial()
    m,d,r=e.model,e.data,e.r
    assert m.opt.timestep==.001
    sid=[m.body(side+'_ankle_link').id for side in ('left','right')]
    jid=[m.joint(side+'_ankle').id for side in ('left','right')]
    out=np.zeros((20000,2,len(names)))
    temp=np.zeros(6)
    tau=np.empty((20000,15))
    assert np.max(m.actuator_forcerange[:,1]) - np.min(m.actuator_forcerange[:,1])<1e-9
    for j in range(1000):
        old=d.ctrl.copy()
        target=np.clip(r.act(d)-r.preload,r.lower,r.upper)+r.preload
        d.ctrl[:]=old+np.clip(np.clip(target,*m.actuator_ctrlrange.T)-old,-np.radians(120)*.02,np.radians(120)*.02)
        for i in range(20):
            mj.mj_step(m,d)
            k=j*20+i
            tau[k]=d.actuator_force
            for h in [0,1]:
                ti=4+10*h
                out[k,h,:4]=[m.actuator_gainprm[ti,0]*(d.ctrl[ti]-d.actuator_length[ti]),m.actuator_biasprm[ti,2]*d.actuator_velocity[ti],d.actuator_force[ti],d.actuator_velocity[ti]]
                out[k,h,13]=d.qfrc_constraint[m.jnt_dofadr[jid[h]]]
                out[k,h,14]=d.ctrl[ti]
                mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_SITE,e.site_ids[h],e.spatial[h],0)
            for nr,c in enumerate(d.contact):
                ga,b=c.geom
                if e.ground not in (ga,b):continue
                g=b if ga==e.ground else ga
                if g not in e.foot:continue
                h=e.foot[g]
                mj.mj_contactForce(m,d,nr,temp)
                coords=c.frame.reshape(3,3)*(1 if ga==e.ground else -1)
                fx,fy,fz=temp[:3]@coords
                mx,my,mz=temp[3:]@coords
                x,y,z=c.pos-d.xanchor[jid[h]]
                ax,ay,az=d.xaxis[jid[h]]
                # normal and tangential moments on the actual revolute joint
                tn=(ax*y-ay*x)*fz
                tt=ax*(mx-z*fy)+ay*(my+z*fx)+az*(mz+x*fy-y*fx)
                xx,yy,zz=c.pos-d.site_xpos[e.site_ids[h]]
                wx,wy,wz,vx,vy,vz=e.spatial[h]
                vt=np.hypot(vx+wy*zz-wz*yy,vy+wz*xx-wx*zz)
                vn=vz+wx*yy-wy*xx
                out[k,h,4:13]+=np.array([fx,fy,fz,x*fz,tn,tt,my+z*fx-x*fz,vn*fz,vt*fz])
    err=None
    if a.trace is not None:
      with np.load(a.trace) as ref:
        err=float(np.max(abs(tau-ref['torque'])))
        assert err<1.e-7,err
        assert np.max(abs(out[:,:,0]+out[:,:,1]-ref['requested'][:,[4,14]]))<1.e-7
    assert np.max(abs(out[:,:,8]+out[:,:,9]-out[:,:,13]))<.0041 # friction loss
    return out,tau,m.actuator_forcerange[0,1],err

def analyse(out,tau,lim,err):
    body=dict(cap_Nm=lim,replay_max_abs_error=err,steps=len(tau),test=a.name,xml=a.xml.name,profile=a.profile.name,profile_sha256=digest(a.profile),xml_sha256=digest(a.xml),duration_s=20,step_s=.001,delay_s=0.,ratio=1.,onset='First Fz >3N sample after 20 consecutive samples with Fz <3N; no additional flight filter',saturation='absolute actuator_force > cap-1e-6',units='world +X forward, positive Z up; all force-weighted, per-contact metrics are from the first touchdown sample unless indicated')
    hits=np.abs(tau)>lim-1.e-6
    ankle=hits[:,[4,14]].any(1)
    body.update(any_sat_ms=int(hits.any(1).sum()),ankle_sat_ms=int(ankle.sum()),non_ankle_sat_ms=int(hits[:,[i for i in range(15)if i%10!=4]].any(1).sum()),ankle_only_ms=int((ankle & (hits.sum(1)==1)).sum()))
    events=[]
    for h,side in enumerate(['left','right']):
        z=out[:,h]
        y=z[:,6]
        touch=np.array([k for k in np.where(y>3.)[0]if k>=20 and y[k-20:k].max()<3])
        band=touch[:,None]+np.arange(15)
        band=band[band[:,-1]<len(z)]
        sat=np.abs(z[:,2])>lim-1.e-6
        times=np.nonzero(sat)[0]
        match=times-touch[np.searchsorted(touch,times,'right')-1]
        pct=sat[band].sum(1)
        med=lambda a:float(np.median(a)) if len(a)else None
        for t,b,c in zip(touch,band,pct):
            events.append(dict(side=side,ms=int(t),sat_ms_15=int(c),Fz_N=y[t],Fx_N=z[t,4],CoP_x_rel_ankle_mm=1.e3*z[t,7]/y[t],normal_Nm=z[t,8],shear_Nm=z[t,9],worldY_Nm=z[t,10],contact_vz_m_s=z[t,11]/y[t],touch_omega_rad_s=z[t,3],peak_omega_rad_s_15=abs(z[b,3]).max(),peak_request_Nm_15=abs(z[b,0]+z[b,1]).max()))
        pen=abs(z[:,0]+z[:,1]);work=z[:,2]*z[:,3]*.001
        body[side]=dict(landings=len(touch),landing_with_sat=int(sum(pct>0)),sat_ms=int(sat.sum()),sat_ms_post_offset=np.bincount(match).tolist(),braking_sat_ms=int(np.sum(sat & (work<0))),sat_speed_abs_median=med(abs(z[sat,3])),sat_P_abs_median=med(abs(z[sat,0])),sat_D_abs_median=med(abs(z[sat,1])),request_abs_p99=np.quantile(pen,.99),request_abs_peak=max(pen),braking_work_J=float(-work.clip(max=0).sum()),sat_braking_work_J=float(-work[sat].sum()),driving_work_J=float(work.clip(min=0).sum()),unsaturated_request_abs_p99=np.quantile(pen[~sat],.99),median_touch={k:med([e[k]for e in events if e['side']==side])for k in events[0]if k not in ('ms','side')})
    body.update(peak_force_N=float(out[:,:,6].max()),total_sat_pct=float(hits.any(1).mean()*100),ankle_sat_pct=float(ankle.mean()*100),rms_max=float(np.max(np.mean(tau**2,0)**.5)),ankle_rms_max=float(np.max(np.mean(out[:,:,2]**2,0)**.5)),ankle_req_max=float(np.max(abs(out[:,:,0]+out[:,:,1]))),ankle_req_p99=float(np.max(np.quantile(abs(out[:,:,0]+out[:,:,1]),.99,axis=0))),median_touch={k:float(np.median([e[k]for e in events]))for k in ['Fz_N','Fx_N','CoP_x_rel_ankle_mm','worldY_Nm','contact_vz_m_s','peak_omega_rad_s_15','peak_request_Nm_15']})
    with (O/f'{a.name}_landing.csv').open('w',encoding='utf-8-sig',newline='')as f:
        w=csv.DictWriter(f,fieldnames=events[0].keys());w.writeheader();w.writerows(sorted(events,key=lambda v:v['ms']))
    y=out[:,:,6]
    sl=out[:,:,12]
    body['instant_slip_mm_s']=np.mean(sl[y>3]/y[y>3])*1000
    body['impulse_slip_mm_s']=sl.sum()/y.sum()*1000
    (O/f'{a.name}_impact.json').write_text(json.dumps(body,indent=2,allow_nan=False)+'\n')
    np.savez_compressed(O/f'{a.name}_impact.npz',trace=out,axes=['left','right'],columns=names)
    print(json.dumps(body,indent=2))

if __name__=='__main__':analyse(*replay())

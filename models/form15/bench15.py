"""Rigid inverse dynamics; identical prescribed poses, foot locations and times for every machine."""
from base import *
import trim as tr
from trim import preload
R=1
import csv
class ConvexHull:
 def __init__(self,a):
  a=sorted(map(tuple,a))
  def half(b):
   h=[]
   for z in b:
    while len(h)>=2:
     u,v=h[-2:]
     if (v[0]-u[0])*(z[1]-v[1])>(v[1]-u[1])*(z[0]-v[0]):break
     h.pop()
    h.append(z)
   return h[:-1]
  p=np.array(half(a)+half(a[::-1]))
  w=np.roll(p,-1,axis=0)-p
  normals=np.stack([w[:,1],-w[:,0]],axis=1)/np.linalg.norm(w,axis=1)[:,None]
  self.equations=np.column_stack([normals,-np.sum(normals*p,axis=1)])
  assert np.max(self.equations@np.column_stack([a,np.ones(len(a))]).T)<1e-8
FILES={'original':D.parent/'duck_torque/run/original.xml','full':D/'model/full.xml','pod':D/'model/pod.xml'}
sides=['left','right']
rating=.980665
def run(fn):
 global y
 params=read(fn.with_suffix(".json"))
 y=tr.y=sole_y+np.array([-1,1])*(params["d"]+params["off"])*.001
 m=mj.MjModel.from_xml_path(str(fn));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 mj.mj_forward(m,d)
 names=[m.actuator(i).name for i in range(m.nu)]
 iq=m.jnt_qposadr[m.actuator_trnid[:,0]];iv=m.jnt_dofadr[m.actuator_trnid[:,0]]
 torso=m.body('torso').id
 feet=[m.site(s+'_sole').id for s in sides];body=[m.body(s+'_ankle_link').id for s in sides]
 target=d.site_xpos[feet].copy();q0=d.qpos.copy()
 hull=[ConvexHull(np.array([d.geom(s+'_sole_%02d'%i).xpos[:2] for i in range(48)])).equations for s in sides]
 mat=np.zeros((m.nv,m.nv));mj.mj_fullM(m,d,mat)
 hold=preload(m,d)
 legs=[i for i,n in enumerate(names) if n.startswith(('left','right'))]
 neck=names.index('neck_pitch')
 answer=dict(kg=m.body_mass.sum(),com_mm=(1000*d.subtree_com[torso]).tolist(),standing_Nm=dict(zip(names,hold)),neck_kg=m.body_subtreemass[m.body('neck_pitch_link').id],neck_inertia_kgm2=mat[iv[neck],iv[neck]]-m.dof_armature[iv[neck]],stand_max_Nm=max(abs(hold[legs])),locked_yaw_kgm2=mat[5,5],locked_pitch_kgm2=mat[4,4])
 dr=np.zeros(m.nu);dr[2:5]=(-1,-2,-1);dr[-3:]=-dr[2:5]
 def pose(t,mode):
  d.qpos[:]=q0
  if mode=='squat':d.qpos[iq]+=np.deg2rad(6*np.cos(2*np.pi*t)-4)*dr
  else:d.qpos[iq[neck]]=np.deg2rad(5*np.cos(2*np.pi*t))
  mj.mj_kinematics(m,d);mj.mj_camlight(m,d);mj.mj_fwdPosition(m,d)
  delta=target-d.site_xpos[feet]
  np.testing.assert_allclose(delta[0],delta[1],atol=1e-10)
  d.qpos[:3]+=delta[0]
  return d.qpos.copy()
 n=400
 for mode in ['squat','nod']:
  q=np.array([pose(i/n,mode) for i in range(n)])
  v=(np.roll(q,-1,axis=0)-np.roll(q,1,axis=0))*n/2
  a=(np.roll(q,-1,axis=0)-2*q+np.roll(q,1,axis=0))*n**2
  v=np.delete(v,3,axis=1);a=np.delete(a,3,axis=1)

  for f in ([0,1.5,2,2.5,3] if mode=='squat' else [1.5,2.5,3.5]):
   tau=[];info=[];err=[];hits=set()
   for qi,vi,ai in zip(q,v*f,a*f*f):
    d.qpos[:]=qi;d.qvel[:]=vi
    mj.mj_forward(m,d)
    for c in d.contact:
     if not any('sole_' in m.geom(i).name for i in c.geom):hits.add(tuple(m.geom(i).name for i in c.geom))
    mj.mj_fullM(m,d,mat)
    # M includes rotor inertia; passive includes dampers. Dry friction is approximated by its opposing bound.
    required=mat@ai+d.qfrc_bias-d.qfrc_passive+m.dof_frictionloss*np.sign(vi)*(abs(vi)>1e-7)
    F=required[:3];moment=d.xmat[torso].reshape(3,3)@required[3:6]+np.cross(qi[:3],F)
    x=-moment[1]/F[2];cy=moment[0]/F[2]
    l=(cy-y[1])/(y[0]-y[1])
    dx=(x*F[1]-cy*F[0]-moment[2])/(y[0]-y[1])
    ext=np.zeros(m.nv);slack=1.;mu=0;low=1e3
    for j,w in enumerate([l,1-l]):
     force=w*F+np.array([(1-2*j)*dx,0,0])
     mj.mj_applyFT(m,d,force,np.zeros(3),np.array([x,y[j],0]),body[j],ext)
     mu=max(mu,np.linalg.norm(force[:2])/max(force[2],1e-10));low=min(low,force[2])
     slack=min(slack,-np.max(hull[j]@np.array([x,y[j],1.])))
    err.append(np.max(np.abs(required[:6]-ext[:6])))
    tau.append((required-ext)[iv])
    info.append([mu,slack*1e3,low,F[2]/m.body_mass.sum()/9.80665])
   A=np.array(tau);I=np.array(info);legmax=np.max(abs(A[:,legs]),axis=0)
   assert max(err)<1e-8
   ok=bool(min(I[:,2])>0 and max(I[:,0])<=.75 and min(I[:,1])>=0 and not hits)
   item=dict(leg_max_Nm=max(legmax),leg_axis=names[legs[np.argmax(legmax)]],neck_max_Nm=max(abs(A[:,neck])),all_max_Nm=np.max(abs(A)),leg_rms_max_Nm=max(np.sqrt(np.mean(A[:,legs]**2,axis=0))),peak_Nm=dict(zip(names,np.max(abs(A),axis=0))),max_residual=max(err),min_support_N=min(I[:,2]),min_cop_edge_mm=min(I[:,1]),mu_req=max(I[:,0]),peak_bodyweights=max(I[:,3]),z_travel_mm=np.ptp(q[:,2])*1e3,max_speed_rad_s=np.max(abs(v))*f,contacts=sorted(hits),contact_ok=ok,model_torque_ok=bool(np.all(np.abs(A)<m.actuator_forcerange[:,1][None,:])))
   answer[f'{mode}{f}']=item
   gain=m.actuator_forcerange[:,1]/rating
   rr=np.ones(m.nu)
   if gain[5]>1:rr[5]=R
   mot_speed=v[:,iv]*f*rr[None,:]
   item.update(equiv_peak=float(np.max(abs(A)/gain)),neck_motor_peak=float(item['neck_max_Nm']/gain[5]),motor_speed_peak_rad_s=float(np.max(abs(mot_speed))),neck_motor_speed_peak=float(np.max(abs(mot_speed[:,5]))))

 return answer


if __name__=='__main__':
 result={name:run(D/'scene'/(name+'.xml')) for name in ['reference','preload','bridge','B0','simple','flat']}
 save(D/'data/motion.json',result)
 for key,row in result.items():print(key,*[round(row[i]['equiv_peak'],4) for i in ('nod2.5','nod3.5','squat3')],row['squat3']['leg_axis'],row['squat3']['contact_ok'])

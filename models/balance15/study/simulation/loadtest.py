"""Matched vertical excursions and matched nods, floating-base inverse dynamics with two flat feet."""
from verify import D,O,mj,np,save
from pathlib import Path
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
def bodyload(case,ofs):
 m=mj.MjModel.from_xml_path(str(D/(case+'.xml')))
 d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 ids=[m.body(x+'_ankle_link').id for x in ('left','right')]
 target=d.site_xpos[1:].copy();y=target[:,1]+np.array([-1,1])*ofs*.001
 hull=[ConvexHull(np.array([d.geom(s+'_sole_%02d'%j).xpos[:2]for j in range(48)])).equations for s in ('left','right')]
 names=[m.actuator(i).name for i in range(m.nu)]
 key=d.qpos.copy()
 pts=d.xpos[[4,5,6]][:,[0,2]].copy();v0=np.diff(pts,axis=0);l1,l2=np.linalg.norm(v0,axis=1);x,z=pts[2]-pts[0]
 theta=np.arctan2(v0[:,0],-v0[:,1])
 result=dict(kg=m.body_mass.sum(),cm=d.subtree_com[1]*1000,points_mm=pts*1000,head_cm_mm=d.subtree_com[7]*1000,neck_mm=d.xpos[7]*1000,hip_knee_mm=-v0[0,0]*1e3,neck_arm_mm=1e3*(d.xpos[7,0]-d.subtree_com[7,0]),extra_z_mm=1000*(np.sqrt((l1+l2)**2-x*x)+z),angles=np.rad2deg(key[7:]),cop_bias_mm=ofs)
 mat=np.empty((m.nv,m.nv));traces={};N=360
 for name,drop,angle,hz in [('stand',0.,0.,0.),('nod2.5',0.,5.,2.5),('nod3.5',0.,5.,3.5),('dip_10',.010,0.,3.),('dip_15',.015,0.,3.),('dip_20',.020,0.,3.),('dip_15_2Hz',.015,0.,2.)]:
  Q=np.tile(key,(N,1))
  for i,u in enumerate(np.cos(np.arange(N)*(2*np.pi/N))):
   dz=drop*(u-1)*.5
   zz=z-dz
   L=np.hypot(x,zz);phi=np.arctan2(x,-zz)
   first=phi-np.arccos((L**2+l1**2-l2**2)/(2*L*l1));second=phi+np.arccos((L**2+l2**2-l1**2)/(2*L*l2))
   dh,ds=theta-[first,second]
   Q[i,2]+=dz;Q[i,9:12]+=[dh,dh-ds,-ds];Q[i,19:22]-=[dh,dh-ds,-ds];Q[i,12]+=np.deg2rad(angle*u)
  V=np.delete((np.roll(Q,-1,0)-np.roll(Q,1,0))*(N*hz/2),3,axis=1)
  A=np.delete((np.roll(Q,-1,0)+np.roll(Q,1,0)-2*Q)*(N*hz)**2,3,axis=1)
  traces[name]=np.rad2deg(Q[:,7:]);T=[];slack=[];loads=[];mu=[];err=[];hit=[]
  for qi,vi,ai in zip(Q,V,A):
   d.qpos[:]=qi;d.qvel[:]=vi;mj.mj_forward(m,d)
   assert np.max(abs(d.site_xpos[1:]-target))<1.e-8
   for c in d.contact:
    if not any('sole_' in m.geom(i).name for i in c.geom):hit.append([m.geom(i).name for i in c.geom])
   mj.mj_fullM(m,d,mat);R=d.xmat[1].reshape(3,3)
   need=mat@ai+d.qfrc_bias-d.qfrc_passive+m.dof_frictionloss*np.sign(vi)*(abs(vi)>1.e-7)
   F=need[:3];M=R@need[3:6]+np.cross(qi[:3],F)
   xx,cy=-M[1]/F[2],M[0]/F[2];l=(cy-y[1])/(y[0]-y[1]);df=(xx*F[1]-cy*F[0]-M[2])/(y[0]-y[1])
   ext=np.zeros(m.nv)
   for j,w in enumerate([l,1-l]):
    force=w*F+np.array([(1-2*j)*df,0,0])
    mj.mj_applyFT(m,d,force,np.zeros(3),np.array([xx,y[j],0]),ids[j],ext)
    slack.append(-max(hull[j]@[xx,y[j],1])*1e3);loads.append(force[2]);mu.append(np.linalg.norm(force[:2])/force[2])
   err.append(np.max(abs((need-ext)[:6])))
   T.append((need-ext)[6:])
  assert max(err)<1e-7
  T=np.array(T);mag=np.max(abs(T),0);rm=np.mean(T*T,0)**.5;speed=np.max(abs(V[:,6:]),0)
  result[name]=dict(max_Nm=max(mag),axis=names[mag.argmax()],neck_max=mag[5],rms_max=max(rm),peak_speed=max(speed),speed_axis=names[speed.argmax()],max_deg=np.rad2deg(Q[:,7:].max(0)),min_deg=np.rad2deg(Q[:,7:].min(0)),peak=dict(zip(names,mag)),stats_T0=T[0],min_edge_mm=min(slack),min_support=min(loads),mu=max(mu),contact_ok=bool(min(loads)>0 and not hit and min(slack)>=0 and max(mu)<.75),limit_ok=bool((Q[:,7:]>=m.jnt_range[1:,0]).all() and (Q[:,7:]<=m.jnt_range[1:,1]).all()),max_residual=max(err))
  print(case,name,names[mag.argmax()],*[round(float(v),4)for v in [max(mag),mag[5],max(rm),max(speed),min(slack)]],result[name]['contact_ok'],result[name]['limit_ok'])
 if case in ('balance','ready'):np.savez_compressed(O/(case+'_poses_deg.npz'),**traces)
 return result
if __name__=='__main__':save(O/'loadcases.json',{v:bodyload(v,x)for v,x in [('simple',3),('narrow',9.7),('balance',9.7),('ready',9.7)]})

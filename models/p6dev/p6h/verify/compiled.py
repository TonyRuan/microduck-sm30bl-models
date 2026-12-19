"""Independent MuJoCo runtime cross-check for links, positive definite dynamics, mapped mesh coordinates and preload."""
from pathlib import Path
import numpy as np, json,hashlib,sys
import mujoco as mj
here=Path(__file__).resolve().parent;sim=here.parent/'P6H_Sim/P6/simulation'
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def rot(q):
 a=np.empty(9);mj.mju_quat2Mat(a,q);return a.reshape(3,3)
def run(stem):
 p=sim/(stem+'.xml');a=json.loads((here/(stem+'_assets.json')).read_text())
 assert a['xml_sha256']==sha(p),'Rerun validate.py first'
 m=mj.MjModel.from_xml_path(str(p));d=mj.MjData(m);mj.mj_resetData(m,d);mj.mj_forward(m,d)
 assert (m.nbody,m.njnt,m.nu,m.nq,m.nv)==(17,16,15,22,21)
 assert np.allclose(np.rad2deg(m.jnt_range[[4,14]]),[[-86,50],[-50,86]],atol=1e-6)
 assert abs(1e3*m.body_mass.sum()-a['total_g'])<1e-6
 assert np.allclose(d.subtree_com[1]*1000,a['reference_com_mm'],atol=1.e-6)
 full=np.zeros((3,3));parts=[]
 for i in range(1,m.nbody):
  b=m.body(i);w=b.mass[0];link=a['links'][b.name]
  pos=d.xipos[i];R=d.ximat[i].reshape(3,3)
  J=R@np.diag(m.body_inertia[i])@R.T
  e=abs(J-link['tensor_kg_m2']).max();rel=e/max(np.linalg.eigvalsh(J))
  parts.append([abs(w*1000-link['mass_g']),np.linalg.norm(pos*1000-link['com_mm']),e,rel])
  v=pos-d.subtree_com[1]
  full+=J+w*((v@v)*np.eye(3)-np.outer(v,v))
 maxerr=np.max(parts,axis=0);ferr=abs(full-a['reference_inertia_kgm2']).max()
 assert np.all(maxerr<[1e-6,1.e-6,1.e-8,1.e-4]),maxerr
 assert ferr<1.e-8,ferr
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 q=np.empty((m.nv,m.nv))
 try:mj.mj_fullM(m,d,q)
 except TypeError:mj.mj_fullM(m,q,d.qM)
 low=np.linalg.eigvalsh(q).min()
 assert low>0
 # In the static standing trim, net vertical reactions are distributed about the two sole points.
 ctr=d.subtree_com[1];y=np.array([d.site(s+'_sole').xpos[1]for s in ('left','right')])+np.array([-1,1])*.0097
 f=np.linalg.solve([[1,1],list(y)],[1,ctr[1]])
 JtF=np.zeros(m.nv)
 for s,frac,yi in zip(('left','right'),f,y):
  jac=np.zeros((3,m.nv))
  mj.mj_jac(m,d,jac,None,np.array([ctr[0],yi,0.]),m.body(s+'_ankle_link').id)
  JtF-=m.body_mass.sum()*frac*jac.T@m.opt.gravity
 surplus=(d.qfrc_bias-d.qfrc_spring-JtF)[6:]-(d.ctrl-d.qpos[7:])*m.actuator_gainprm[:,0]
 result=dict(mujoco=mj.__version__,xml_sha256=sha(p),model=stem,mass_g=1000*m.body_mass.sum(),reference_com_mm=a['reference_com_mm'],link_max_error_g_mm_kgm2_relative=maxerr,whole_inertia_error_kgm2=ferr,standing_mass_matrix_min_eigenvalue=low,standing_com_mm=ctr*1000,standing_preload_max_error_Nm=abs(surplus).max(),standing_reaction_fraction_left_right=f,knee_limits_deg=np.rad2deg(m.jnt_range[[4,14]]))
 print(stem,maxerr,ferr,low,abs(surplus).max(),flush=True)
 assert abs(surplus).max()<6.e-6,'Call preload for this updated XML'
 return result
if __name__=='__main__':
 results=[run(x)for x in ('seat','balance')]
 (here/'compiled.json').write_text(json.dumps(results,default=lambda x:x.tolist(),indent=2))

"""Matched poses only. Compare gravity (velocity=0) and kinetic coefficient about neck."""
from sync import *
import mujoco as mj
def collect(base):
 m=mj.MjModel.from_xml_path(str(base/'seat.xml'));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0)
 j=m.joint('neck_pitch').dofadr[0];d.qvel[:]=0
 def sample():
  mj.mj_forward(m,d);unit=np.zeros(m.nv);unit[j]=1;ans=np.zeros_like(unit)
  mj.mj_mulM(m,d,ans,unit)
  return [d.qfrc_bias[j],ans[j]]
 stand=sample();allq=[]
 for f in sorted((D/'P6G_Sim/out/nominal_new').glob('*.npz')):
  for q in np.load(f)['qpos'][2000::20]:
   d.qpos[:]=q;allq.append(sample())
 return np.array(stand),np.array(allq)
a,A_=collect(O);b,B_=collect(S)
data=dict(columns=['neck_pitch_gravity_Nm','locked_other_dof_inertia_kg_m2'],samples=len(B_),stride_ms=20,stand_before=a,stand_after=b,stand_inertia_reduction_pct=100*(1-b[1]/a[1]),max_abs_same_pose_gravity_delta_Nm=abs(B_[:,0]-A_[:,0]).max(),range_inertia_reduction_pct=np.percentile(100*(1-B_[:,1]/A_[:,1]),[0,50,100]))
print(data);save(P/'checks/neck_inertia.json',data)

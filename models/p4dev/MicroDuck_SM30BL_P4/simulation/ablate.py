"""Mechanism ablation in the simulator only. The optional ideal spring has no physical hardware."""
from drive import *
import sys
sys.path.insert(0,str(D.parent/'recovery'))
import validate_recovery as vr
from multiprocessing import Pool
default_build=vr.build
def test(case):
 name,scenario,k,center=case
 def changed(*a,**kw):
  m=default_build(*a,**kw)
  if k:
   j=m.joint('neck_pitch').id;adr=m.jnt_qposadr[j]
   m.jnt_stiffness[j]=k;m.qpos_spring[adr]=center*RAD
   m.key_ctrl[0,5]+=k*(m.key_qpos[0,adr]-center*RAD)/m.actuator_gainprm[5,0]
  return m
 vr.build=changed
 try:x=vr.run(scenario,xml=D/(name+'.xml'))
 finally:vr.build=default_build
 y=dict(model=name,center_deg=center,stiffness_Nm_rad=k,neck_sat_ms=x['time_saturated_by_motor_ms']['neck_pitch'])
 y.update({key:x[key] for key in ('case','mechanical_limit_joint','mechanical_limit_over_deg','maximum_abs_rad_s','stance_last_second','returned_inside_envelope','saturated_ms','peak_ground_N','peak_5ms_ground_N')})
 return y
def static():
 m=load('trainer');rows={}
 for key in ['stand','prone','back']:
  d=vr.setup(m,key);rows[key]=dict(gravity_torque_Nm=d.qfrc_bias[11],neck_kg=m.body_subtreemass[7])
 return rows
if __name__=='__main__':
 jobs=[(name,s,k,c)for name,group in [('balance',[(0,0)]),('trainer',[(0,0)]+[(k,c) for k in [.3,.5,.7,.9,1.15]for c in [-9,-17,-23]])]for k,c in group for s in ['ff','fb','prone','back']]
 with Pool(4) as p: out=p.map(test,jobs,chunksize=1)
 save(Path(sys.argv[1])if len(sys.argv)>1 else Path('ablation.json'),dict(neck=static(),tests=out))
 for i in range(0,len(out),4):
  batch=out[i:i+4];print(batch[0]['model'],batch[0]['stiffness_Nm_rad'],batch[0]['center_deg'],[(int(a['stance_last_second']),round(a['mechanical_limit_over_deg'],3),round(a['neck_sat_ms']))for a in batch],flush=True)

"""Compute drive command demand at integration instants and recomputed report instants."""
import numpy as np,json,mujoco as mj,hashlib
from pathlib import Path
D=Path(__file__).resolve().parent
T=D.parents[1]/'training'
read=lambda p:json.loads(p.read_text())
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
r=read(T/'results/verified.json')
path=T/'runs/pilot/commands.npz'
assert sha(path)==r['command_sha256']
m=mj.MjModel.from_xml_path(str(T/'model/scene.xml'));j=m.actuator_trnid[:,0]
assert np.allclose(m.actuator_gear[:,0],1) and np.all(m.actuator_trntype==0)
assert np.array_equal(m.jnt_dofadr[j],np.arange(6,21))
a=np.load(T/'results/verified.npz')
commands=np.load(path);cmd=commands['ctrl'];u=np.repeat(cmd,20,axis=0)
qp=a['qpos'][:,m.jnt_qposadr[j]];vel=a['qvel'][:,m.jnt_dofadr[j]]
loads=a['loads'];tor=a['torque_Nm']
kp=m.actuator_gainprm[:,0];kv=-m.actuator_biasprm[:,2];cap=m.actuator_forcerange[:,1]
assert np.allclose(kp,-m.actuator_biasprm[:,1])
raw_post=(u-qp[1:])*kp-vel[1:]*kv
err=float(abs(np.clip(raw_post,-cap,cap)-tor[1:]).max())
assert err<1e-8
raw=(u-qp[:-1])*kp-vel[:-1]*kv
tau=np.clip(raw,-cap,cap)
print('error',err,'sensitivity',[(k,v['reason'],v['seconds'],v['termination_detail']) for k,v in read(T/'results/sensitivity20.json')['tests'].items()])
def longest(q):
 ends=np.diff(np.r_[False,q,False].astype(int));return int((np.flatnonzero(ends==-1)-np.flatnonzero(ends==1)).max(initial=0))
def rms(x):return float(np.sqrt(np.mean(x*x)))
rows=[]
for i in range(15):
 name=m.actuator(i).name
 v=vel[:-1,i];x=np.abs(raw[:,i]);t=tau[:,i];s=x>=cap[i]-1e-8
 mot=t*v>0
 speed=abs(v);lo=loads[:-1,0 if i<10 else 1];stance=lo>=3.
 p=int(x.argmax());errpos=np.degrees(u[:,i]-qp[:-1,i])
 r1=dict(name=name,pre_peak=x[p],pre_peak_t=p*.001,peak_load=lo[p],speed_at_raw_peak=v[p],peak_error_deg=errpos[p],
   ctrl_deg=np.degrees([cmd[:,i].min(),cmd[:,i].max()]).tolist(),qpos_deg=np.degrees([qp[:,i].min(),qp[:,i].max()]).tolist(),
   rms=rms(t),raw_rms=rms(x),raw_p99=np.quantile(x,.99),cap_pct=s.mean()*100,longest_ms=longest(s),raw_post_peak=np.max(abs(raw_post[:,i])),
   mean_abs=np.mean(abs(t)),p95_speed_on_cap=np.quantile(speed[s],.95) if s.any() else 0,
   peak_speed=speed.max(),peak_mot_speed=speed[mot].max(initial=0),peak_oncap_mot_speed=speed[s&mot].max(initial=0),
   above_no_load_pct=100*np.mean(speed>np.pi/3/.137),cap_mot_pct=100*np.mean(mot[s]) if s.any() else 0,
   speed_at_cap_median=np.median(speed[s]) if s.any() else 0,
   other_foot_below_3N_when_at_cap_pct=100*np.mean(loads[:-1,1-(0 if i<10 else 1)][s]<3.) if s.any() else 0,mean_load_at_cap=lo[s].mean() if s.any() else 0,stance_pct_among_cap=100*stance[s].mean() if s.any() else 0,
   stance_rms=rms(t[stance]),swing_rms=rms(t[~stance]),peak_power_W=np.max(t*v),
   max_1s_rms=float(np.sqrt(np.convolve(t*t,np.ones(1000)/1000,'valid').max())),
   rate_deg_s=float(np.degrees(abs(np.diff(cmd[:,i])).max())/.02))
 rows.append(r1)
 if 'knee' in name:print(r1)
(D/'drive.json').write_text(json.dumps(dict(command_sha256=sha(path),model_sha256=sha(T/'model/robot.xml'),mass_kg=r['mass_kg'],steps=len(tau),error_Nm=err,rows=rows),indent=2))

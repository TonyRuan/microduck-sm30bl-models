"""Diagnostic oracle for identical recorded trajectories. Not a transmission model."""
from verify import np,O,save
def check(file):
 z=np.load(O/(file+'.npz'))
 q=z['torque'];v=z['vel'];raw=z['requested'];n=z['actuators'];ank=np.array(['ankle'in k for k in n])
 rates=[]
 for ratio,eff in [(1,1),(1.2,.9),(1.25,.9),(1.4,.9)]:
  speed=np.where(ank,ratio,1)*v
  demand=q/np.where(ank,ratio*eff,1)
  rms=np.mean(demand*demand,0)**.5
  rates.append(dict(ratio=ratio,assumed_efficiency=eff,max_rms=max(rms),axis=n[rms.argmax()],peak_rotation=max(abs(speed).max(0)),ankle_speed_drive=max(abs(speed)[(speed*demand>0)&ank]),ankle_speed_brake=max(abs(speed)[(speed*demand<0)&ank])))
 other=~ank;rest=np.sqrt(np.mean(q[:,other]**2,0))
 peak=np.unravel_index(abs(v).argmax(),v.shape)
 return dict(rates=rates,floor_rms=max(rest),next_axis=n[other][rest.argmax()],other_hit_pct=np.mean(np.any(abs(q[:,other])>.980664,1))*100,peak_axis=n[peak[1]],peak_power_W=v[peak]*q[peak],peak_speed_time_s=peak[0]/1000)
if __name__=='__main__':save(O/'gearing.json',{k:check(k)for k in ['simple_full_control','balance_tuned']})

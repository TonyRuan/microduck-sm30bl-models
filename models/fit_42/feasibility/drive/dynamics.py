from review import *
d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
K=[3,13];idx=m.jnt_dofadr[j][K]
log=np.empty((len(u),2,6))
for i,target in enumerate(u):
    d.ctrl[:]=target
    mj.mj_step(m,d)
    log[i,:,0]=d.qfrc_actuator[idx]
    log[i,:,1]=d.qfrc_bias[idx]
    log[i,:,2]=d.qfrc_constraint[idx]
    log[i,:,3]=d.qfrc_passive[idx]
    log[i,:,4]=d.qacc[idx]
    log[i,:,5]=d.qvel[idx]
print('max actuator discrepancy',abs(log[:,:,0]-tau[:,K]).max(),'qvel discrepancy',abs(log[:,:,5]-vel[1:,K]).max())
assert np.allclose(log[:,:,0],tau[:,K],atol=1e-8)
def summary(ix):
 applied,bias,reaction,passive,acc,speed=log[:,ix].T
 mask=abs(applied)>=cap[K[ix]]-1e-8
 orient=np.sign(applied[mask])
 mean=lambda arr:float(np.mean(arr[mask]*orient))
 moving=applied+reaction+passive-bias
 moment_per_force=abs(reaction[mask])/np.maximum(loads[:-1,ix][mask],.1)
 output=dict(knee=m.actuator(K[ix]).name,at_cap_signed_mean=dict(actuator=mean(applied),constraint=mean(reaction),bias=mean(bias),passive=mean(passive),inertia=mean(moving)),effective_reaction_moment_arm_mm_10_50_90=np.percentile(1000*moment_per_force,[10,50,90]).tolist(),
     settled_after_2s_at_cap_percent=100*mask[2000:].mean(),settled_peak_raw_PD=np.max(abs(raw[2000:,K[ix]])),
     settled_q99_raw_PD=np.quantile(abs(raw[2000:,K[ix]]),.99),longest_settled_ms=longest(mask[2000:]),
     speed_deg_s_max=float(np.degrees(abs(speed).max())),excess_actuation_power_pct=100*np.mean((applied*vel[:-1,K[ix]]>0)&(abs(applied)>np.clip(3*cap[K[ix]]*(1-abs(vel[:-1,K[ix]])/(np.pi/3/.137)),0,cap[K[ix]])+1e-6)))
 print(output)
 return output
(D/'dynamics.json').write_text(json.dumps([summary(k) for k in (0,1)],indent=2))

from basic import *
def evaluate(c,f):
 U=np.load(f)
 d,z=start(c);q=[];v=[];tau=[];reaction=[];floor=[];stat=[];load=[];other=[];top=[]
 G=m.geom('ground').id;feet=np.zeros(m.ngeom,dtype=int);feet[m.geom_bodyid==6]=1;feet[m.geom_bodyid==16]=2
 limit=mj.mjtConstraint.mjCNSTR_LIMIT_JOINT
 for u in np.vstack((U,np.tile(st,(100,1)))):
  d.ctrl[:]=u
  for _ in range(20):
   v.append(d.qvel.copy());speed=d.qvel[6:]/(73*2*np.pi/60)
   m.actuator_forcerange[:,0]=-.980665*np.clip((1+speed)*3,.0001,1.)
   m.actuator_forcerange[:,1]=.980665*np.clip((1-speed)*3,.0001,1.)
   mj.mj_step(m,d)
   q.append(d.qpos.copy());tau.append(d.actuator_force.copy())
   rc=np.zeros(15)
   for n in np.flatnonzero(d.efc_type==limit):
    rc[d.efc_id[n]-1]=abs(d.efc_force[n])
   reaction.append(rc)
   buf=np.zeros(6);contact=np.zeros(3);head=0
   for n,(a,b)in enumerate(d.contact.geom):
    if a==G or b==G:
     j=b if a==G else a
     mj.mj_contactForce(m,d,n,buf)
     contact[feet[j]]+=buf[0]
     if m.geom_bodyid[j]in (8,9,10,11):head+=buf[0]
   floor.append(contact);top.append(head)
 q=np.array(q);v=np.array(v);tau=np.array(tau);r=np.array(reaction);touch=np.array(floor)
 tilt=np.degrees(np.arccos(np.clip(up(q[:,3:7])@up(m.key_qpos[0,3:7]),-1,1)))
 good=(tilt<5)&(abs(q[:,2]-m.key_qpos[0,2])<.012)&(np.linalg.norm(v[:,:3],axis=1)<.06)
 good&=np.linalg.norm(v[:,3:6],axis=1)<.45
 good&=np.all(touch[:,1:]>3,axis=1)&(touch[:,0]<1)
 err=np.maximum(m.jnt_range[1:,0]-q[:,7:],q[:,7:]-m.jnt_range[1:,1])/RAD
 foot=np.flatnonzero(~good)
 x=dict(file=f,controls=len(U),max_slew_deg_s=np.max(abs(np.diff(np.vstack([st,U,st]),axis=0)))*50/RAD,stable=bool(good[-1000:].all()),settled_s=(foot[-1]+1)*.001,max_error_deg=err.max(),peak_abs_speed=np.max(abs(v[:,6:])),max_motoring_speed=np.max(np.where(v[:,6:]*tau>.001,abs(v[:,6:]),0)),peak_ground_N=touch.sum(axis=1).max(),peak_head_N=np.max(top),peak_5ms_head_N=np.convolve(top,np.ones(5)/5,'valid').max(),peak_reaction_Nm=r.max(),reaction_by_axis={m.joint(i+1).name:dict(peak_Nm=r[:,i].max(),ms=(r[:,i]>.01).sum(),over_deg=err[:,i].max())for i in range(15)if r[:,i].max()>0})
 print(c,x['stable'],round(float(x['settled_s']),3),round(float(x['max_error_deg']),3),round(float(x['peak_reaction_Nm']),3),round(float(x['peak_head_N']),2),flush=True)
 np.save(Path(f).stem+'_q.npy',q)
 return x
if __name__=='__main__':
 save('variant2/exact.json',{f:evaluate(c,f)for c,f in zip(sys.argv[1::2],sys.argv[2::2])})

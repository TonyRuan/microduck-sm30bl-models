from side import *
from probe.seat import support
Z=np.load('retain.npz')
res={}
for i in (0,1,13,29):
 a=jobs[i];k=a['case'];u=Z[k]
 assert np.array_equal(u[:100],U[k][:100])
 m,d,a=prep(i)
 want=test(i,u[100:])
 d=setup(m,k,a.get('pitch',0),a.get('roll',0))
 maxhard=0.
 for j,t in enumerate(u):
  for b in range(20):
   if b==a.get('lag',0):d.ctrl[:]=t
   limit(m,d,LIMIT*a.get('ratio',1.));support(a,d);mj.mj_step(m,d)
   if j>=100:
    rr=np.where(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT))[0]
    if len(rr):maxhard=max(maxhard,abs(d.efc_force[rr]).max())
 end=np.r_[fwd(d.qpos[3:7]),d.qpos[2],np.linalg.norm(d.qvel)]
 print(i,end,np.max(abs(end-want[:5])),maxhard,flush=True)
 res[i]=dict(end=end,delta=np.max(abs(end-want[:5])),maxhard=maxhard)
save('parity.json',res)

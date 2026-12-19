from pre import *
def reflex(m,case,p,tuck=28,tau=.18,gain=1.,K=90.,brake=0.,n0=0,start=.0,bend=1.,yaw=0,show=False,rec=False,stop=4,extra=0,roll=0,dt=.001,endpoint=None):
 d=init(m,case,extra=extra,roll=roll)
 old=d.ctrl.copy();out=[];stance=hang(m,qlegs(tuck))
 arms=m.key_ctrl[0].copy();ep=endpoint if endpoint is not None else []
 H=p['z0']
 for i in range(round(stop*50)+len(ep)):
  v=angle(d)+12.7
  if i<stop*50:
   goal=stance.copy() if i>=round(n0*50) else arms.copy()
   if i>=start*50:
    # estimated pitch cue
    sig=np.clip((v+tau*d.qvel[4]/DEG)*gain/28,-1,1)
    goal[5]=np.clip(arms[5]+(23 if sig>0 else 39)*DEG*sig,-.88,.24)
    goal[6]=np.clip(arms[6]-(32 if sig>0 else 47)*bend*DEG*sig,-.55,.88)
    goal[9]=DEG
   if abs(v)<1.5 and abs(d.qvel[4])<.1:goal[5:7]=stance[5:7]
  else:goal=ep[i-round(stop*50)]
  old+=np.clip(goal-old,-K*.02*DEG,K*.02*DEG)
  if show and i%5==0:print(i,round(v,1),round(d.qpos[2]*1000),round(d.qvel[4],1),np.round(d.qpos[9:14]/DEG,1),np.round(old[5:7]/DEG,1))
  z=rollout(m,d,old,keep=rec,dt=dt)
  if rec:out.append(z)
 if rec:return d,np.vstack(out)
 return d
def diag(m,d,a):
 q=a[:,7:22];v=a[:,22:37];tau=a[:,37:52]
 angle_error=np.maximum(q-m.jnt_range[1:,1],m.jnt_range[1:,0]-q)/DEG
 score=abs(angle(d)+12.7)
 drive=np.where(tau*v>.001,abs(v),0)
 return np.array([score,round(d.qpos[2]*1e3),drive.max(),np.max(np.maximum(0,angle_error[:,5])),np.max(np.abs(v[:,5])),np.max(a[:,-1]),np.sum((np.abs(tau)>.975).any(axis=1)),np.max(q[:,5])/DEG,np.min(q[:,5])/DEG])
def job(arg):
 p,t,k,f,g,b,case,dt=arg
 m=loadP(**p);m.opt.timestep=dt
 d,a=reflex(m,case,p,tuck=p['k'],tau=t,K=k,n0=f,gain=g,bend=b,dt=dt,rec=True)
 z=diag(m,d,a)
 print(round(p['r']*1000),round(p['z0']*1000),int(p['mass']*1000),t,k,f,g,b,case,*np.round(z,2),flush=True)
 return z
if __name__=='__main__':
 m0=pilot()
 variants=[(m0,t,k,f,g,b)for t in [.0,.2,.5]for k in [120,190]for f in [0.,1.5]for g in [.7]for b in [1.]]
 X=['prone','back','ff','fb']
 with Pool(3)as pool: vals=pool.map(job,[(*a,c,.001)for a in variants for c in X],chunksize=1)
 print('sum')
 for a,v in zip(variants,np.array(vals).reshape(len(variants),len(X),-1)):print(a[1:],np.round(v[:,0],1),np.round(v[:,3],2),np.round(v[:,6]))

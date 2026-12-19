from reflex import *
def evaluate(arg):
 case,amp,speed,weight=arg
 p=pilot(weight=weight)
 m=loadP(**p)
 if case in ('fl','fr'):
  d=init(m,case,roll={'fl':1,'fr':-1}[case]*(47-amp))
 else:
  d=init(m,'stand');d.qvel[1]=speed
 z=[];f=[]
 for i in range(145):
  a=rollout(m,d,d.ctrl,keep=True)
  z.append(d.qpos[2]);f.extend(a[:,-1])
  u=rot(d.qpos[3:7])
  if abs(u[1])>.999:break
 print(case,amp,speed,weight,round(d.qpos[2]*1000),np.round(u,2),round(np.max(f)),flush=True)
if __name__=='__main__':
 with Pool(3)as pool:
  pool.map(evaluate,[(c,a,0,w)for w in [300]for c in ('fl','fr')for a in (20,25,30,35,40,42,45,47)]+[('stand',0,v,300)for v in (.5,.65,.75,.8,.9,1.,1.1,1.2,1.5)],chunksize=1)

from rollstudy import *
from run import cases as suite
class Tune(Controller):
 def enter(self,k,g):
  super().enter(k,g)
  if k=='roll':
   self.seq=U['swing'].copy()
   self.seq[:,2]+=self.angle*RAD*np.interp(np.arange(len(self.seq)),[14,24,30,38],[0,1,1,0])
def verify(args,angles):
 m=apparatus(args);d=setup(m,args['case'],args.get('pitch',0.),args.get('roll',0.))
 cap=LIMIT*args.get('ratio',1.);lag=args.get('lag',0)
 agent=Tune(m,d);agent.angle=0;cm=contactmap(m)
 def step(d,u,info):
  for j in range(20):
   if j==lag:d.ctrl[:]=u
   limit(m,d,cap);s=support(args,d);mj.mj_step(m,d)
   if info is not None:
    w=0.
    for b,(f,k) in enumerate(d.contact.geom):
     if f*k or cm[f+k]!=3:continue
     buf=np.zeros(6);mj.mj_contactForce(m,d,b,buf);w+=buf[0]
    info.append([w,s.max(),*d.actuator_force])
 for i in range(470):
  u,stage=agent.act(d)
  if agent.phase=='roll':break
  if agent.phase in ('reject','rise'):return []
  step(d,u,None)
 else:return []
 out=[]
 for angle in angles:
  ag=copy.deepcopy(agent);state=copy.copy(d);ag.angle=angle
  ag.seq[:,2]+=angle*RAD*np.interp(np.arange(len(ag.seq)),[14,24,30,38],[0,1,1,0])
  info=[];step(state,u,info)
  for i in range(1,140):
   v,k=ag.act(state);step(state,v,info)
  ag.act(state);a=np.array(info)
  row=dict(tag=args['tag'],angle=float(angle),success=ag.phase=='rise',phase=ag.phase,peak5_head=float(np.convolve(a[:,0],np.ones(5)*.2,'valid').max()),peak_stop=float(a[:,1].max()),rms=float(np.max(np.sqrt(np.mean(a[:,2:]**2,axis=0)))),neck_rms=np.mean(a[:,7]**2)**.5,log=ag.log)
  print(row['tag'],angle,int(row['success']),round(row['peak5_head'],2),round(row['peak_stop'],2),round(row['rms'],4),flush=True)
  out.append(row)
 return out
if __name__=='__main__':
 jobs=int(sys.argv[1]);rows=[]
 if sys.argv[2]=='nominal':seq=[dict(case=k,tag=k)for k in CASES];angs=[0,3,5,7,9,10,11,13,15]
 else:
  seq=[z for z in suite(sys.argv[2])if z['case'] in CASES];angs=[0,7,10]
 for i,x in enumerate(seq[jobs::2]):
  rows+=verify(x,angs)
  save(P/f'{sys.argv[2]}{jobs}.json',rows)

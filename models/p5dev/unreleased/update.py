from pathlib import Path
p=Path('evaluate.py');s=p.read_text()
s=s.replace('def __init__(self,m):','def __init__(self,m,lag,cap,plan,tries):\n  self.lag=lag;self.cap=cap;self.plan=plan;self.tries=tries;self.adapt=None')
s=s.replace('  self.pi=Controller(self.m);self.pi.reset(d)','''  self.pi=Controller(self.m);self.pi.reset(d)
  if self.plan and kind in ('front','back'):
   from planner import Adapt
   name='back' if kind=='back'else self.pi.kind
   self.pi=Adapt(self.m,name,self.lag,self.cap,self.plan,self.tries);self.pi.kind=name;self.pi.reset(d)
   self.adapt=dict(log=self.pi.log,best=self.pi.best,seconds=self.pi.seconds)
   if self.pi.failed:self.phase='stop' ''')
s=s.replace(' if brace:\n  k=',""" if brace and name in ('fl','fr'):
  from side_policy import SideBrace
  br=SideBrace(m);br.reset(d)
 elif brace:
  k=""")
s=s.replace('agent=Recovery(m);','agent=Recovery(m,lag,cap,args.get("plan"),args.get("tries",2));')
s=s.replace('passed=bool(ok[wait+after-50:wait+after].all());',"""passed=bool(ok[wait+after-50:wait+after].all());""")
s=s.replace('result=dict(**args,route=',"""result=dict(**args,planner=agent.adapt,route=""")
s=s.replace("name];rise","name];rise")
s=s.replace("ok=np.zeros(N,bool);", "stops=np.zeros((T,15));ok=np.zeros(N,bool);")
s=s.replace('   for b,(s,k) in',"""   if d.nefc:
    for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
     jid=d.efc_id[row]
     if jid>=1:stops[t,jid-1]=abs(d.efc_force[row])
   for b,(s,k) in""")
s=s.replace("peak5_ground=peak","stop_Nm=stops[s].max(),stop_ms=int((stops[s].max(1)>.01).sum()),stop_axis=m.actuator(int(stops[s].max(0).argmax())).name,peak5_ground=peak")
s=s.replace("ctrl=ctrl[:N],touch=", "ctrl=ctrl[:N],stop=stops[:T],touch=")
s=s.replace("p=argparse.ArgumentParser();","p=argparse.ArgumentParser();p.add_argument('--plan',choices=['matched','blind']);")
s=s.replace("'after':a.seconds","'after':a.seconds,'plan':a.plan")
p.write_text(s)

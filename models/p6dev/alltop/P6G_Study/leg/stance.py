"""Held-out load combinations of the force patches. Opposed tangential loads generate a yaw couple."""
from bench import *
def measure(dom,h,mesh):
 fe=FEM(h,dom,mesh)
 assert fe.F.shape[1]==12
 C=np.zeros((12,5))
 C[[4,5],0]=.5                 # two-point toe load
 C[[0,1],1]=.5                 # two-point heel load
 C[[2,3],2]=[.5,-.5]           # lateral roll couple
 C[[8,11],3]=[.5,-.5]          # pitch
 C[[7,10],4]=[.5,-.5]          # yaw
 fe.F=fe.F@C
 return fe.solve(np.ones(len(fe.ij)),1.)[0]
def check(name,tags):
 dom=Hard(name)
 for h in GRID['foot']:
  q=measure(dom,h,dom.p.copy().apply_transform(dom.T))
  for tag in tags:
   f=D/'candidates'/tag/(name+'.stl')
   p=measure(dom,h,tr.load(f).apply_transform(dom.T))
   stats=dict(case=['toe','heel','roll','pitch','yaw'],P6F=q.tolist(),candidate=p.tolist(),ratio=(q/p).tolist(),h=h,sha256=hashlib.sha256(f.read_bytes()).hexdigest())
   print(name,tag,h,np.round(q/p,5),flush=True)
   (D/'fea'/tag/(name+'_stance_%g.json'%h)).write_text(json.dumps(stats,indent=2))
if __name__=='__main__':
 for name in ('left_foot','right_foot'):check(name,['R14'])

from reflex import pretarget
from react import *
def prepare(j=0,br=0,l=0):
 m=build(XML);records=np.loadtxt('react1.log')
 z=records[np.argsort(records[:,2])[j],-13:]
 pc=json.loads((D/'v3/side_params.json').read_text())
 pc['right_tucked']=dict(goal_rad=target(m,z[:10],1).tolist(),ticks=list(map(round,z[-3:])))
 for n,s,i in [('right',1,br),('left',-1,l)]:
  b=np.load('fall'+str(s)+'.npy')[i];p,q,r=map(round,b[-3:])
  pc[n]['brace_rad']=pretarget(m,b,s).tolist();pc[n]['brace_ticks']=[p,max(0,q-p),r]
 for n in pc:
  if 'delta_deg'in pc[n]:del pc[n]['delta_deg']
 (D/'v4/side_params.json').write_text(json.dumps(pc,indent=2)+'\n')
 return pc
if __name__=='__main__':prepare(*map(int,sys.argv[1:]))

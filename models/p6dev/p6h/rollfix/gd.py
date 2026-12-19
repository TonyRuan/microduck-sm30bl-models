from pathlib import Path
import sys
BASE=Path(__file__).resolve().parent.parent/'P6H_Sim/P6'
sys.path.insert(0,str(BASE/'geom'))
from cadcheck import *
g=Guard(BASE/'simulation/seat.xml',exact=True)
i=g.names.index('rear_tray');j=g.names.index('left_ankle/rear_plugs')
print(i,j,g.node[i],g.node[j],flush=True)
req=fcl.DistanceRequest()
def run(name,step=5):
 a=np.load(name);q=a[:,::step].reshape(-1,15)
 rr,tt=g.fk(q)
 ds=[]
 for R,T in zip(rr[:,g.node[j]],tt[:,g.node[j]]):
  g.objects[j].setTransform(fcl.Transform(R,T))
  ds.append(fcl.distance(g.objects[i],g.objects[j],req,fcl.DistanceResult()))
 b=np.array(ds).reshape(6,-1);print(name,b.min(1).round(3),b.argmin(1)*step,flush=True)
if __name__=='__main__':
 for n in [10,7,5,4,6,8,9,11,12,3,13,14,15]:
  if Path('probe%d.npy'%n).exists():run('probe%d.npy'%n)

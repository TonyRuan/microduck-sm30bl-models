from pathlib import Path
import numpy as np,sys
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from core import save
from controller import commands,routes
picks=dict(fb=2,fl=46,back=302)
if __name__=='__main__':
 updated=dict(commands)
 for k,i in picks.items():
  with np.load(here/(k+'_picks.npz')) as z:updated[k]=z[str(i)]
 for k,source in [("prone","left"),("right","ff")]:updated[k]=np.vstack([updated[k][:-140],commands[source][-140:]])
 np.savez_compressed(here/'commands.npz',**updated)
 save(here/'routes.json',{k:dict(routes[k],end=len(u),rise_start=len(u)-140,choice=picks.get(k),final_reference={'prone':'left','right':'ff'}.get(k,k))for k,u in updated.items()})

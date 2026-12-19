"""Use the separate three-face trial set and replace the three numerical reactions with passive forces."""
from pathlib import Path
import sys
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent))
from core import *
from evaluate import run,Pool
indexes=np.array([5,2,12]);signs=np.array([1,1,-1])
def apparatus(args):
 m=load('seat',args.get('g',235));m.geom_friction[m.geom_contype>0,0]=args.get('mu',.75)
 m.jnt_range[3,0]-=30*RAD;m.jnt_range[6,0]-=30*RAD;m.jnt_range[13,1]+=30*RAD
 return m
def support(args,d):
 q=-signs*d.qpos[7+indexes];v=-signs*d.qvel[6+indexes]
 compression=q-(np.array([55.,54.,54.])+args.get('offset',.025))*RAD
 t=np.where(compression>0,np.maximum(0.,args.get('K',355.)*compression+args.get('C',.43)*v),0.)
 d.qfrc_applied[6+indexes]=t*signs
 return t
def test(k):
 y=run(dict(case=k,seat=True),here/'runs')
 print(k,y['getup'],y['aborted'],y['settle'],round(y['rise']['stop_Nm'],3),round(y['rise']['max_deg'],2),flush=True)
 return y
if __name__=='__main__':
 with Pool(4)as p:z=p.map(test,list(POSES))
 save(here/'runs/nominal.json',z)

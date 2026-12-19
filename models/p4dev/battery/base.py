from pathlib import Path
import numpy as np,json,sys,trimesh as tm
D=Path(__file__).resolve().parent;ROOT=D.parents[1];S=ROOT/'MicroDuck_P3_Sim_R1';B=ROOT/'p3dev/MicroDuck_SM30BL_P3'
sys.path.insert(0,str(S/'geom'))
from cadcheck import Guard,make,dump
def load():
 g=Guard();obj={n:(j,tm.Trimesh(v,f)) for n,j,v,f in g.raw}
 return g,obj
if __name__=='__main__':
 g,obj=load()
 print(g.origin,g.anchors[:7])
 for n,(j,t)in obj.items():
  if j in (0,1,2,3,6,7,8) and t.bounds[0,0]<5:print(n,j,t.bounds.round(1).tolist())

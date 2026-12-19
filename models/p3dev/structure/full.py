from pathlib import Path
import sys,numpy as np,json,hashlib
D=Path(__file__).resolve().parent; R=D.parents[1]
sys.path.insert(0,str(R/'release15/assembly'))
import review as ref
from curves import fast,path2
P=R/'release15/MicroDuck_SM30BL_P1'
base=ref.init
def start():
 for s in ['left','right']:
  ref.files[s+'_foot']=R/'p2study/layout/m0/cad'/(s+'_foot.stl')
  ref.files[s+'_shin']=D/'m27_x0'/(s+'_shin.stl')
 model=base()
 for s,y in [('left',-10.),('right',10.)]:
  vec=np.array([0.,y,0.])
  for i,n in enumerate(model.names):
   if n.startswith(s+'_ankle/')or n=='skin/'+s+'_foot':
    model.replace(i,model.body(i).translate(vec))
  for (item,group),v in ref.portspec.items():
   if group==s+'_ankle':
    v['holes']=(np.array(v['holes'])+vec).tolist()
    if 'center'in v:v['center']=(np.array(v['center'])+vec).tolist()
 return model
if __name__=='__main__':
 ref.init=start;ref.D=D/'accepted'
 ref.run('assembly')

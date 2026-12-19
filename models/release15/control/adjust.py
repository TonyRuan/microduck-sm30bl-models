from produce import *
from second import sc
R=np.array(read('stable.json')['parameters'])
def score(v,n=500):
 t=n*.02;s=v['sec'];y=v['dy0'];sp=v['dx']/max(.01,s-1.1)
 return 2*(t-s)+max(0,.08-sp)*10.+max(0,sp-.09)*3.7+.005*v['yaw']+1.8*y+v['rms']*3.2+v['sat']*.019+max(0,v['vmax']-6)*.028+max(0,5.85-v['hgt'])*.04
def collect(data,count):
 return [data[i:i+count]for i in range(0,len(data)-count+1,count)]
if __name__=='__main__':
 vs=[R]
 for k,g in [(0,.003),(1,.08),(2,.16),(3,.12),(4,.03),(5,.001),(6,.07),(7,.18),(8,.15),(9,.1),(10,.28),(11,.15),(12,.12),(13,.12),(14,.4),(15,.16),(16,.1),(17,.1),(18,.1),(19,.002),(20,.08),(21,.035),(22,.06),(23,.06),(24,.12),(25,1.45),(28,.06)]:
  for s in [1,-1,2,-2]:
   v=R.copy();v[k]+=s*g;vs.append(v)
 sample(vs,'sens.json',[(1,0),(1,10),(.85,0)],500)

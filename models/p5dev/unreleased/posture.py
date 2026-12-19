from core import *
from drive import pose
def command(m,row):
 q,pre=pose(m,row[:5])
 return q,q[7:]+pre
def contacts(m,d):
 return [(m.geom(t.geom[0]).name,m.geom(t.geom[1]).name,round(t.dist*1000,2))for t in d.contact if t.dist<-.0001][:6]
if __name__=='__main__':
 m=load();d=neutral(m);rows=read(D/'logs/static.json')
 for p in [-80,-75,-70,-65,-60,-50,-40,30,35,40]:
  r=rows[str(p)][0];q,u=command(m,r);d.qpos[:]=q;mj.mj_forward(m,d)
  print(p,round(1000*q[2]),np.round((u-q[7:])*12,2)[:7],contacts(m,d))

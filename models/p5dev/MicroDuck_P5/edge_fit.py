"""Refine the yaw and roll target to keep the connector clear during the preparatory motion."""
from edge_train import *
if __name__=='__main__':
 vals=[]
 for yaw in [-9,-8,-7,-6,-4,-2,0,2,4]:
  for roll in [1,3,4,5]:
   x=read(D/'logs/edge.json')[0]
   x['delta_deg'][:2]=[yaw,roll];vals.append(x)
 with Pool(3,initializer=init)as p:
  rows=sorted(p.map(trial,vals),key=lambda a:a['score'])
 save(D/'logs/edge_fit.json',rows)
 for x in rows[:6]:print(x['delta_deg'][:2],round(x['score'],2),x['ready'],round(x['head'],2),round(x['over'],3))

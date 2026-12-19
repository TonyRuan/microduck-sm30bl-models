import sys
sys.path.insert(0,'.')
from holdout import *
import edge
def replay(k):
 base=read('logs/edge_fit.json')[k]
 edge.read=lambda p:base
 x=next(x for x in cases()if x['tag']=='left1_unseen')
 x.update(tag='left1_edge',plan='edge')
 y=run(x,D.parent/('edge%d'%k))
 print(k,y['route'],y['getup'],y['rise']['stop_Nm'],y['rise']['max_deg'],flush=True)
if __name__=='__main__':
 with Pool(3)as p:p.map(replay,[2,5,1])

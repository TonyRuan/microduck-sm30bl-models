import sys
sys.path.insert(0,'.')
from holdout import *
if __name__=='__main__':
 out=D.parent/'fixedresults';out.mkdir(exist_ok=True)
 plans=['refine','calibrated','unseen']
 queue=[];results={t:[] for t in plans}
 for x in cases():queue.append((x,None))
 for method in plans[:2]:
  for x in jobs():
   if x['plan']=='blind':
    x['plan']=method;x['tag']=x['tag'].replace('blind',method);queue.append((x,None))
 with Pool(9) as p:
  for y in p.imap_unordered(infer,queue):
   k=y['tag'].split('_')[-1];results[k].append(y)
   save(out/(k+'.json'), sorted(results[k],key=lambda x:x['tag']))

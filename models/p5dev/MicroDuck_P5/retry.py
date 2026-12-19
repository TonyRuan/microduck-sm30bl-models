"""Additional planning effort only if the first virtual motions fail the standing check."""
from suite import *
def retries(root,dest,n=4):
 dest.mkdir(exist_ok=True,parents=True)
 paths={};jobs=[]
 for area in ('front','back','moving'):
  src=read(root/(area+'_matched.json'));paths[area]=src
  for old in src:
   if old['getup']or not old['planner']:continue
   item=next(x for x in conditions(area)if x['tag']==old['tag']);item['tries']=n
   jobs.append((item,dest if area=='moving' else None))
 save(dest/'cases.json',[x for x,p in jobs])
 revised=[]
 with Pool(6)as p:
  for result in p.imap_unordered(work,jobs):
   revised.append(result);save(dest/'results.json',revised)
if __name__=='__main__':retries(D/'verified',D/'retry')

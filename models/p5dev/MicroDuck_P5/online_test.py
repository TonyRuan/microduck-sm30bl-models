from generalize import *
def infer(pair):
 x=run(pair[0],pair[1]);print(x['tag'],x['getup'],np.round(x['planner']['estimate'],4)if x['planner']and 'estimate'in x['planner']else '-',flush=True);return x
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--method',choices=['calibrated','online','refine'],default='online');p.add_argument('--out',type=Path,default=D/'replay');p.add_argument('--jobs',type=int,default=6);a=p.parse_args();a.out.mkdir(exist_ok=True,parents=True)
 group=[]
 for x in jobs():
  if x['plan']=='blind':
   x['plan']=a.method;x['tag']=x['tag'].replace('blind',a.method);group.append((x,None))
 with Pool(a.jobs)as pool:
  values=[]
  for item in pool.imap_unordered(infer,group):
   values.append(item);save(a.out/(a.method+'.json'),sorted(values,key=lambda x:x['tag']))

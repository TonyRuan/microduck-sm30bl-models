"""Run each scene as an uninterrupted floating-base episode, including the impact."""
from evaluate import *
def conditions(part):
 if part=='front':kinds=['prone','ff']
 elif part=='back':kinds=['back','fb','left','right','fl','fr']
 elif part=='moving':
  for code,dv in [('F',[.56,0]),('B',[-.54,0]),('L',[0,.79]),('R',[0,-.78])]:
   for j,at in enumerate([3.44,3.62]):
    yield dict(case='push'+code,tag='push'+code+str(j),at=at,dv=dv,after=9.,plan='matched',tries=2)
  return
 for c in kinds:
  base=dict(case=c,brace=c in ['fl','fr'],after=9. if part=='back'else 5.8)
  yield dict(base,plan='matched',tries=3,tag=c)
  if c in ['left','right','fl','fr']:continue
  for i,x in enumerate([dict(pitch=-2.),dict(pitch=2.),dict(roll=-2.),dict(roll=2.),dict(wait=1.8),dict(wait=2.2),dict(g=200),dict(g=230),dict(g=240),dict(g=300),dict(lag=3),dict(lag=7),dict(mu=.55),dict(mu=.90),dict(ratio=.90)]):
   yield dict(base,**x,plan='matched',tag=c+str(i),tries=2)
def work(job):
 opts,path=job;out=run(opts,path)
 a=out['rise'];print(opts['tag'],out['route'],out['getup'],round(a['max_deg'],3),round(a['stop_Nm'],2),round(a['peak5_head'],1),out['planner'].get('best',{}).get('key',out['planner'].get('mode','-'))if out['planner']else '-',flush=True)
 return out
def batch(part,mode,workers,path):
 path.mkdir(exist_ok=True,parents=True);jobs=[]
 for opts in conditions(part):
  o=opts.copy();o['plan']=mode if mode!='fixed'else None
  if mode=='blind' and not set(o)&{'lag','g','mu','ratio'}:continue
  out=path if mode=='matched'and (o['tag']==o['case']or part=='moving')else None
  jobs.append((o,out))
 tests=[]
 with Pool(workers)as p:
  for a in p.imap_unordered(work,jobs):
   tests.append(a)
   save(path/(part+'_'+mode+'.json'),sorted(tests,key=lambda x:x['tag']))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('part',choices=['front','back','moving']);p.add_argument('mode',choices=['fixed','matched','blind'])
 p.add_argument('--jobs',type=int,default=4);p.add_argument('--out',type=Path,default=D/'replay')
 a=p.parse_args();batch(a.part,a.mode,a.jobs,a.out)

from smooth import *
from collections import Counter
from hashlib import sha256
time=np.arange(500,826)
delta=8.25*profile(time,500,650,666,825)
need=np.load('needed.npy');print('min margin near constraints',np.min((delta[60:321][None,:]-need)[need>0]),flush=True)
allrows=[];oldcounts=Counter();newcounts=Counter();added=Counter()
order=[54,69,41,75,0,10]+[i for i in range(80) if i not in (54,69,41,75,0,10)]
def absframe(hits):return {k:[t+500 for t in v]for k,v in hits.items()}
for i in order:
 x=source(i)[time]
 y=x.copy();y[:,7]+=np.radians(delta)
 gap=gaps(y)
 new=absframe(g.audit(y,ground=False)['hits'])
 old=absframe(g.audit(x,ground=False)['hits'])
 extra={k:sorted(set(v)-set(old.get(k,[]))) for k,v in new.items() if set(v)-set(old.get(k,[]))}
 allrows.append(dict(i=i,min_mm=gap.min(),frame=int(gap.argmin()+500),new=new,baseline=old,extra=extra,source_sha=sha256((Path('../checkdev')/f'{i}.npz').read_bytes()).hexdigest()))
 oldcounts.update(old.keys());newcounts.update(new.keys());added.update(extra.keys())
 if i in order[:6] or new:print(i,round(float(gap.min()),4),gap.argmin()+500,list(new),list(extra),flush=True)
 if len(allrows)%10==0:print('done',len(allrows),flush=True)
Path('allcases.json').write_text(json.dumps(allrows,indent=1,default=lambda x:x.tolist()))
print('worst',min((t['min_mm'],t['i'])for t in allrows),'old',oldcounts,'new',newcounts,'added',added,flush=True)

from hypothesis import *
from merge import plan
def init():
 global qs
 qs={}
 for c in ('prone','ff','back','left','right','fr','fl','fb'):
  d=setup(m,c);step(d,plan(c)[0]);qs[c]=d
def measure(pair):
 c,u,coeff=pair
 d=copy.copy(qs[c]);opt[:]=coeff
 z,t=step(d,u,True);e,h,v,r=metrics(m,d)
 ok=e<.0872 and abs(h-.203)<.012 and v<.06 and r<.45
 tau=np.abs(t[:,43:58]);exc=tau>LIMIT+1.e-6
 return dict(case=c,caps=coeff,ok=ok,stop=z[8],over=z[0],drive=z[3],sum=z[10],neck=z[12],hip=z[11],ms=exc.sum(0)[[2,5,12]],excess=exc.any(1).sum(),peak=tau.max(0)[[2,5,12]],energy=z[7])
if __name__=='__main__':
 cases=['prone','ff','back','left','right','fr','fl','fb']
 with Pool(6,initializer=init)as pool:
  v=[];u=ref('prone')
  for x in pool.imap_unordered(measure,[(c,u,[n,h,a,b])for c in cases for n in (1.25,1.45,1.65,1.85)for h in (1.08,1.28,1.52) for a,b in [(46,49),(42,46),(44,48)]],chunksize=2):
   v.append(x)
   if x['ok']and x['over']<.01:print(x['case'],x['caps'],x['ms'],round(x['stop'],4),flush=True)
 save('sweep.json',v)

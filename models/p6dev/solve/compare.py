from elastic import *
def init():
 global ds
 ds={c:start(c)for c in ('prone','ff')}
def measure(args):
 c,g,k,h=args;d=copy.copy(ds[c])
 opt[:]=[g,k,h]
 u=ref(c);z,t=step(d,u,True)
 error,height,v,om=metrics(m,d)
 ok=bool(error<.0872 and abs(height-.203)<.012 and v<.06 and om<.45)
 return dict(case=c,g=g,k=k,h=h,ok=ok,stats=z,err=error,height=height,spring=max(0.,-g*RAD-t[:,12].min())*k,neck=t[:,12].min()/RAD,hip=t[:,9].min()/RAD)
if __name__=='__main__':
 js=[(c,g,k,h)for c in ['prone','ff']for g in [25,35,40,43,44,45,46,47,48,49,50,51,52]for k in [1.1,2.,3.5,5.,7.,10.,14.,19.]if k*(55-g)*RAD<1.25 for h in [0.,3.]]
 with Pool(5,initializer=init)as p:
  out=[]
  for y in p.imap_unordered(measure,js,chunksize=2):
   out.append(y)
   if y['ok']:print(y['case'],y['g'],y['k'],y['h'],np.round([y['neck'],y['hip'],y['spring'],y['stats'][0],y['stats'][8]],3),flush=True)
 save(here/'compare.json',out)

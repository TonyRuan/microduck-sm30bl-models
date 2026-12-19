from sweep import *
from elbow import rails
pre=Path(__file__).resolve().parent.parent/'main'/'pre.xml'
def pilot(r=222,x=0,y=146,h=168,k=28,skip=20,weight=225,w=5,sub=None,**kw):
 kw=dict(**kw)
 p=params(r*.001,h*.001,k=k,A=105,skip=skip,off=x*.001,H=y*.001,w=w*.001)
 return dict(**p,mass=weight*.001,new=sub or pre,**kw)
def cases():
 for r in (220,224,228):
  for weight in (180,300):
   for h,k in [(168,28),(173,24)]:
    yield pilot(r=r,h=h,k=k,weight=weight)
if __name__=='__main__':
 v=list(cases())
 with Pool(3)as pool: vals=pool.map(once,[(p,c)for p in v for c in ('prone','back','ff','fb','fl','fr')],chunksize=1)
 z=np.array(vals).reshape(len(v),6)
 for p,x in zip(v,z):print(round(p['r']*1000),round(p['mass']*1000),round(p['z0']*1000),x.round(1))

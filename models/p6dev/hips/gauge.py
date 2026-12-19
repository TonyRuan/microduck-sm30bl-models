"""Conservative coaxial pass gauge for the unthreaded M3 clearance holes."""
from build import *
def plugs(body,key):
 result=[]
 for port in data[key]['ports']:
  for number,h in enumerate(port['holes'],1):
   h=np.array(h);n=np.array(port['normal'])
   tests={}
   for diam in [3.,3.15,3.2,3.25,3.3]:
    # Circumscribe the exact pin using 64 flat faces.
    gauge=pin(.5*diam/np.cos(np.pi/64),h,n,-.01,5.15)
    tests[diam]=(body^gauge).num_tri()==0
   result.append(dict(joint=port['joint'],index=number,center=h,pass_gauge_diam_mm=tests))
 return result
if __name__=='__main__':
 (root/'checks').mkdir(exist_ok=True)
 for k in data:
  src=root/f'cad/{k}.stl'
  old=plugs(shape(load_stock(k)),k)
  new=plugs(shape(tm.load(src)),k)
  assert all(row['pass_gauge_diam_mm'][3.15] for row in new)
  assert all(o['pass_gauge_diam_mm']==n['pass_gauge_diam_mm'] for o,n in zip(old,new))
  save(root/f'checks/{k}_gauge.json',dict(sha256=sha(src),matching_P5=True,holes=new))
  print(k,[max(d for d,ok in row['pass_gauge_diam_mm'].items() if ok) for row in new])

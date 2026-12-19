from model import *
from scipy import ndimage as nd
import re
m=tm.load(D/'print/lower_bill.stl');X=np.asarray(json.loads((D/'trials/11044/lower_bill.json').read_text())['print_to_cad'])
off=np.r_[110.-m.bounds.mean(0)[:2],-m.bounds[0,2]]
p=np.zeros(3);e=0;tag='';paths=[];layer=-1
for line in (D/'probe.txt').read_text().splitlines():
 if line.startswith(';TYPE:'):tag=line[6:]
 if line.startswith(';LAYER:'):layer=int(line[7:])
 if not line.startswith(('G0 ','G1 ','G92 ')):continue
 old=p.copy();oe=e
 for a,b in re.findall(r'([ZEYX])([-\d.]+)',line):
  if a=='E':e=float(b)
  else:p['XYZ'.index(a)]=float(b)
 if e>oe and tag.startswith('SUPPORT') and np.linalg.norm(p-old)>.0001:
  n=int(np.ceil(np.linalg.norm(p-old)/.22));paths.append(np.linspace(old,p,n,endpoint=False)+.5*(p-old)/n-off-[0,0,.1])
pts=np.concatenate(paths);cad=tm.transform_points(pts,X)
mask=(cad[:,0]>92)&(cad[:,0]<134)&(np.abs(cad[:,1])<59)&(cad[:,2]<338)
print(len(pts), mask.sum(),flush=True);report={'support_samples':len(pts),'roi':int(mask.sum())}
if mask.sum():
 pts=pts[mask]
 print(cad[mask].min(0), cad[mask].max(0),flush=True)
 # lower jaw cavity with enough border for probe to escape through both sides
 d=.32
 edges=[np.arange(a,b,d)for a,b in [(51,116),(-4,150),(-4,24)]]
 body=F.grid(m,edges)
 dist=nd.distance_transform_edt(~body)*d
 q=tuple(np.array([np.floor((p-l[0])/d).astype(int)for p,l in zip(pts.T,edges)]))
 print('in body',body[q].mean(),flush=True)
 report['bounds']=[cad[mask].min(0),cad[mask].max(0)]
 for r in [.8,1.2,1.6]:
  available=dist>=r
  for name,reach in [('below',np.logical_and.accumulate(available,axis=2)),('above',np.logical_and.accumulate(available[:,:,::-1],axis=2)[:,:,::-1]),('any',nd.binary_propagation(available&(np.arange(body.shape[2])==0),mask=available))]:
   g=nd.distance_transform_edt(~reach)[q]*d
   report[str(2*r)+'_'+name]=dict(hit_fraction=(g<=r+.28).mean(),max_gap_mm=g.max()-r,at=cad[mask][g.argmax()])
   print(r,name,(g<=r+.28).mean(),g.max()-r,flush=True)
save(D/'support.json',report)

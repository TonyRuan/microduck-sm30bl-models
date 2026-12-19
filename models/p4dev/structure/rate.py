"""Rank subtractive half-spaces with least modal work. Homogeneous elasticity screen."""
from base import *
from itertools import product
def sample(k):
 f=np.load(D/'trial'/f'{k}.npz');org=f['org'];dx=f['dx'];me=f['mask'];pts=org+(np.argwhere(me)+.5)*dx;cost=f['arr'][me]
 # Exclude all six-neighbor disconnected voxels.
 a=cost>0
 return pts[a],cost[a],dx
def guard(k):
 m=stock(k);T=print_tf(k);Q=(m.vertices@T[:3,:3].T)+T[:3,3]
 keep=m.vertices[Q[:,2]<.31]
 guards=[]
 for v in layout[k]['ports']:
  n=np.array(v['normal']);L=tm.geometry.align_vectors([0,0,1],n)[:3,:3]
  theta=np.arange(28)/14*np.pi
  for t in [0,3.6,4.3]:
   ring=np.array([4.8*np.sin(theta),4.8*np.cos(theta),0*theta+t]).T@L.T
   guards.extend(h+ring for h in v['holes'])
 points=np.concatenate(guards+[keep])
 from scipy.spatial import ConvexHull
 return points[ConvexHull(points).vertices]
def screen(k):
 p,c,dx=sample(k);print(k,len(p),dx,c.mean(),flush=True);g=guard(k)
 # Upper bound on first-order strain contribution by local modal norm. Conservative screen only.
 V=stock(k).volume
 dirs=np.array([v for v in product(range(-4,5),repeat=3)if np.gcd.reduce(np.abs(v))==1])
 parts=[];res=[]
 for v in dirs:
  h=p@v;a=1.*np.ceil(max(g@v))
  good=np.where(h>=a+.05)[0]
  if len(good)<.012*len(p):continue
  s=good[np.argsort(h[good])[::-1]]
  csum=np.cumsum(c[s])/len(p)
  for budget in [.004,.008,.015,.03]:
   n=int(np.searchsorted(csum,budget))
   if n<.012*len(p):continue
   lim=a if n==len(s)else round(max(a,h[s[n]]+.1),3)
   z=(h>lim)
   parts.append(z)
   res.append(dict(v=v,d=lim,cost=round(c[z].sum()/len(p),4),saved=round(V*.00127*z.mean(),2),pct=round(100*z.mean(),2)))
 ids=sorted(range(len(res)),key=lambda i:res[i]['saved']*(1-min(.95,res[i]['cost']*21)),reverse=True)
 profiles=[]
 for i in ids:
  if not all(np.sum(parts[i] & parts[j])<.56*sum(parts[i]) for j in profiles):continue
  profiles.append(i)
  if len(profiles)>12:break
 save(D/'trial'/f'{k}_opt.json', [res[i]for i in profiles])
 for i in profiles[:10]: print(res[i],flush=True)
if __name__=='__main__':
 for k in keys:screen(k)

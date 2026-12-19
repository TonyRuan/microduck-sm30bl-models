from sync import *
sys.path.insert(0,str(R/'P6/geom'))
from cadcheck import Guard,fcl
import trimesh as tm,manifold3d as md
def model(z):
 n,j,v,f=z
 verts,idx=np.unique(v,axis=0,return_inverse=True);m=tm.Trimesh(verts,idx.ravel()[f],process=False)
 # remove zero area repeated facets caused by STL quantization

 return m
def solid(g,i):
 m=model(g.raw[i])
 try:s=md.Manifold(md.Mesh64(np.array(m.vertices),np.array(m.faces,dtype=np.uint64)))
 except Exception:return None
 if s.status()==md.Error.NoError:return s
 return None
def scan():
 old=Guard(O/'seat.xml',exact=True);new=Guard(S/'seat.xml',exact=True)
 assert old.names==new.names
 diffs={};calls=0
 changed={k for k,v in read(D/'changes.json').items() if v['adopt']}
 ss={}
 def s(g,i):
  if (g,i)not in ss:ss[g,i]=solid(g,i)
  return ss[g,i]
 for i,n in enumerate(new.names):
  for j in range(i):
   y=new.names[j]
   if not {n.split('/')[-1],y.split('/')[-1]}&changed:continue
   if (abs(new.mid[i]-new.mid[j])>new.half[i]+new.half[j]+.0001).any():continue
   calls+=1
   def hit(g):return bool(fcl.collide(g.objects[i],g.objects[j],fcl.CollisionRequest(),fcl.CollisionResult()))
   h=hit(old);now=hit(new)
   if not now:continue
   if now:
    prior,after=[[s(g,i),s(g,j)]for g in [old,new]]
    vals=[]
    for p in [prior,after]:
     vals.append((p[0]^p[1]).volume()if all(x is not None for x in p)else None)
    diffs[n+' / '+y]=dict(old=h,same=bool(new.node[i]==new.node[j]),mm3=vals)
    if not h or (None not in vals and vals[1]>vals[0]+.02):print(n,y,h,vals,flush=True)
 print(calls,len(diffs))
 save(D/'zero.json',dict(pairs=calls,intersections=diffs))
if __name__=='__main__':scan()

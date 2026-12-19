from pathlib import Path
import sys,json,numpy as np,trimesh as tm
D=Path(__file__).resolve().parent;R=D.parents[1]
sys.path.insert(0,str(R/'agile_hardware'))
import audit
def guard():
 g=audit.CadGuard()
 skip={'skin/'+s for s in ['camera_blank','lamp_blank','eye_ring']}
 off=[i for i,k in enumerate(g.names) if k in skip]
 g.pairs=g.pairs[~np.isin(g.pairs,off).any(axis=1)]
 for i,name in enumerate(g.names):
  if i in off:continue
  k=name.split('/')[-1]
  if k in audit.files:
   name=name.replace('skin/','').replace('/','__')
   audit.replace(g,i,audit.files[k],np.array(audit.parts[name]['matrix']))
 return g
def scan(g,a,b,delta):
 b=np.asarray(b);a=np.asarray(a)
 M=np.array(delta)
 l=g.mid-g.half;h=g.mid+g.half
 pairs=np.nonzero((np.minimum(h[a,None],h[b]+M)-np.maximum(l[a,None],l[b]+M)>1e-4).all(2))
 for i in a: g.objects[i].setTranslation(np.zeros(3))
 for j in b: g.objects[j].setTranslation(M)
 return [(g.names[i],g.names[j]) for i,j in zip(a[pairs[0]],b[pairs[1]]) if g.fcl.collide(g.objects[i],g.objects[j],g.request,g.fcl.CollisionResult())]
def group(g,p):return [i for i,n in enumerate(g.names) if n.startswith('left_'+p+'/')]
if __name__=='__main__':
 g=guard()
 for a,b in [('hip_pitch','knee'),('knee','ankle')]:
  for z in [-3,0,2,4]:
   for x in range(-12,14):
    h=scan(g,group(g,a),group(g,b),[x,0,z])
    print(a,b,x,z,'yes'if not h else str(h[0]))

from pathlib import Path
import sys,json
D=Path(__file__).resolve().parent; P=D.parent; H=P/'topo/head'; G=P/'alltop/P6G_FDM'
sys.path.insert(0,str(H))
from base import layout,tr,solid,md,np,mesh,V
def src(s):return tr.load(V/f'head_{s}.stl')
def groups(m,axis,e=.002):
 good=abs(m.face_normals[:,axis])<e
 import scipy.sparse as sp
 i,j=m.face_adjacency.T
 k=good[i]&good[j]
 c=sp.coo_matrix((np.ones(k.sum()),(i[k],j[k])),shape=(len(good),len(good)))
 n,l=sp.csgraph.connected_components(c,directed=False)
 for tag in np.unique(l[good]):
  fi=np.where(l==tag)[0]
  v=m.vertices[np.unique(m.faces[fi])]
  area=m.area_faces[fi].sum()
  if area<15:continue
  yield fi,v,area
if __name__=='__main__':
 s=sys.argv[1];m=src(s)
 for a in map(int,sys.argv[2:]):
  print('AXIS',a)
  for f,v,w in groups(m,a):
   print(f[0],len(f),round(w,2),v.min(0).round(2),v.max(0).round(2))

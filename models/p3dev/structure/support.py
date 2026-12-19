import sys,json,copy,hashlib,itertools,os
from pathlib import Path
import numpy as np
import trimesh as tm,manifold3d as md
from scipy.linalg import eigh
D=Path(__file__).resolve().parent;R=D.parents[1];P=R/'release15/MicroDuck_SM30BL_P1/simulation/assets';B=R/'p2study/layout'
sys.path.insert(0,str(R/'form15/width/open'))
import stiff
fe=stiff.fe
k='left_shin';orig=copy.deepcopy(fe.layout[k]['ports'])
baseline=B/'d10_x0'
load=lambda p:json.loads(p.read_text())
def dump(p,obj):p.write_text(json.dumps(obj,indent=2,default=lambda t:t.tolist(),allow_nan=False)+'\n')
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
solid=lambda m:md.Manifold(md.Mesh64(np.array(m.vertices,dtype=float),np.array(m.faces,dtype=np.uint64)))
def tri(m):
 a=m.to_mesh64();return tm.Trimesh(a.vert_properties[:,:3],a.tri_verts)
def pin(h,n,start,end,r):
 a=tm.geometry.align_vectors([0,0,1],n);a[:3,3]=h+start*n
 return md.Manifold.cylinder(end-start,r,r,48).transform(a[:3])
def box(c,size):return md.Manifold.cube(size,center=True).translate(c)
def compliance(result):
 v=np.linalg.inv(result['stiffness']);f=[[11.,0.],[-12.,0.],[42.,0.],[8.,-20.],[8.,20.],[37.,-16.],[37.,16.]]
 return np.array([t@v@t for t in [np.array([0.,0.,1.,y,19.5-x,0.])for x,y in f]])
def fea(file,dx,raw=False):
 fe.layout[k]['ports']=copy.deepcopy(orig)
 old=D/('reference_'+str(dx)+'.json')
 if not old.exists():
  if dx in (1.8,1.4):r=load(B/'accepted'/f'shin_{dx}.json')['P1']
  else:r=fe.test(k,dx,P/(k+'.stl'))
  dump(old,r)
 ref=load(old)
 meta=load(baseline/(k+'.json'))
 for f,(c,n,h) in zip(fe.layout[k]['ports'],meta['ports']):f.update(center=c,normal=n,holes=h)
 if raw:
  import inspect
  code=inspect.getsource(fe.test)
  code=code.split('    inv=np.linalg.inv')[0]+"""    return kp,ids,xyz,U,inds,ke,org"""
  space=vars(fe).copy();exec(code,space)
  kp,ids,xyz,U,inds,ke,org=space['test'](k,dx,file)
  e,V=eigh(kp,ref['stiffness']);U=U@V
  w=U[ids,:]
  energy=((ke@w)*w).sum(1)/e
  assert np.allclose(energy.sum(0),1.)
  return org+(inds+.5)*dx,energy,e
 new=fe.test(k,dx,file);ratios=np.array(ref['compliance'])/np.array(new['compliance']);ev=eigh(new['stiffness'],ref['stiffness'])[0]
 return dict(P1=ref,current=new,retained_stiffness_axis=ratios,retained_stiffness_all=ev,patches=compliance(ref)/compliance(new))
if __name__=='__main__':
 p,e,v=fea(baseline/'left_shin.stl',1.8,True)
 for j in [0,1]:
  print(j,v[j])
  for a in range(3):
   print(a,[(q,round(e[(p[:,a]>=q)&(p[:,a]<q+4),j].sum(),3))for q in range(int(p[:,a].min())-1,int(p[:,a].max())+1,4)])
  inds=np.argsort(-e[:,j])[:15]
  print(np.column_stack([p[inds],100*e[inds,j]]).round(2))

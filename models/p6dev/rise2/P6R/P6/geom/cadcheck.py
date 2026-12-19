"""15-axis P6 CAD validator. All joint inputs in radians, root translation in m.
Loads actual XML art and supplements it with the fixed and moving hardware meshes.
Checks inter-link triangles including each servo's rotating pieces. Bed clearance
is calculated separately from the exact support function of the CAD vertices.
"""
from pathlib import Path
import json, argparse, hashlib, time, itertools
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
import fcl
D=Path(__file__).resolve().parent
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def vec(t):return np.fromstring(t,sep=' ')
def dump(p,z):Path(p).write_text(json.dumps(z,indent=2,ensure_ascii=False,allow_nan=False,default=lambda a:a.tolist())+'\n')
def stl(file):
 buf=file.read_bytes()
 raw=np.frombuffer(buf,offset=84,dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('attr','<u2')]))['v'].reshape(-1,3)
 return raw.astype(float),np.arange(len(raw),dtype=np.int32).reshape(-1,3)
def make(v,f):
 b=fcl.BVHModel();b.beginModel(len(f),len(v));b.addSubModel(v,f);b.endModel()
 return fcl.CollisionObject(b)
class Guard:
 def __init__(self,xml=D.parent/'simulation'/'balance.xml',groups=False,exact=False):
  self.xml=Path(xml).resolve();xml=ET.parse(self.xml);self.hashes={'xml':sha(self.xml),'hardware.npz':sha(D/'hardware.npz')}
  art={m.attrib['name']:m for m in xml.findall('.//asset/mesh')}
  torso=xml.find('.//body');self.origin=vec(torso.attrib['pos'])*1000.
  self.joints=[];self.parents=[];self.anchors=[];self.axes=[];self.lim=[]
  raw=[];meshes={}
  def visit(b,node,offset):
   if 'quat'in b.attrib:raise ValueError('Expected identity body orientation at zero.')
   if node:
    j=b.find('joint');self.joints.append(j.attrib['name']);self.anchors.append(offset)
    self.axes.append(vec(j.attrib['axis']));self.lim.append(vec(j.attrib['range']))
    assert all(vec(j.attrib['pos'])==0)
   for x in b.findall('geom[@class="art"]'):
    k=x.attrib['mesh'];m=art[k];name=x.attrib['name'].removeprefix('vis_').replace('__','/')
    if k not in meshes:
     file=self.xml.parent/xml.find('compiler').get('meshdir','')/m.attrib['file']
     meshes[k]=stl(file);self.hashes[m.attrib['file']]=sha(file)
    v,f=meshes[k];rot=Rotation.from_quat(np.roll(vec(x.attrib['quat']),-1)).as_matrix()
    placed=(v*vec(m.attrib['scale'])*1000.)@rot.T+offset+1000.*vec(x.attrib['pos'])
    raw.append((name,node,placed,f))
   for child in b.findall('body'):
    self.parents.append(node);visit(child,len(self.parents),offset+vec(child.attrib['pos'])*1000.)
  visit(torso,0,self.origin)
  assert self.joints==[s+'_'+k for s in ('left',)for k in ('hip_yaw','hip_roll','hip_pitch','knee','ankle')]+['neck_pitch','head_pitch','head_yaw','head_roll','mouth']+['right_'+k for k in ('hip_yaw','hip_roll','hip_pitch','knee','ankle')]
  with np.load(D/'hardware.npz',allow_pickle=False)as a:
   for i,(name,j)in enumerate(json.loads(str(a['meta']))):
    raw.append((name,j,np.asarray(a[f'v{i}'],float),np.asarray(a[f'f{i}'],np.int32)))
  assert len(raw)>=280
  self.lim=np.array(self.lim);self.axes=np.array(self.axes);self.anchors=np.array(self.anchors)
  self.names=[x[0]for x in raw];self.node=np.array([x[1]for x in raw]);self.n=len(raw)
  self.objects=[make(v,f)for n,j,v,f in raw]
  self.request=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
  self.result=fcl.CollisionResult()
  self.mid=np.array([(v.min(0)+v.max(0))*.5 for n,j,v,f in raw])
  self.half=np.array([np.ptp(v,axis=0)*.5 for n,j,v,f in raw])
  self.active=np.where(self.node[:,None]!=self.node[None,:],1,0).astype(bool)
  self.active=np.triu(self.active,k=1)
  self.adj=np.array([-1]+self.parents)
  self.far=self.active & (self.adj[self.node[:,None]]!=self.node[None,:]) & (self.adj[self.node[None,:]]!=self.node[:,None])
  self.groups=groups
  self.cache=False;self.certs=[]
  self.sig=hashlib.sha256(json.dumps([self.hashes,self.names,self.node.tolist(),self.joints,self.anchors.tolist()],sort_keys=True).encode()).hexdigest()
  signature=hashlib.sha256(json.dumps([self.names,self.node.tolist(),self.joints,self.parents,self.anchors.tolist(),self.axes.tolist()],sort_keys=True).encode())
  for n,j,v,f in raw:
   signature.update(np.ascontiguousarray(v,dtype='<f8').tobytes())
   signature.update(np.ascontiguousarray(f,dtype='<i4').tobytes())
  self.surface_sig=signature.hexdigest()
  cert=D/(self.xml.stem+'_intervals.json')
  if cert.exists()and not exact:
   stored=json.loads(cert.read_text())
   if stored['sig']==self.sig or stored.get('surface_sig')==self.surface_sig:
    self.cache=True
    for i,proof in enumerate(stored['intervals']):
     a,b=proof['covered_rad'];bounds=[]
     for pair,regions in proof['uncertain']:
      x,y=[self.names.index(k)for k in pair]
      bounds.extend((l,r,x,y)for l,r in regions)
     self.certs.append((a,b,bounds))
  self.raw=raw
  if groups:
   self.node_objects=[]
   for j in range(16):
    vv=[];ff=[];i=0
    for _,b,v,f in raw:
     if b==j:vv.append(v);ff.append(f+i);i+=len(v)
    self.node_objects.append(make(np.vstack(vv),np.vstack(ff)))
  self.surf=[]
  for name,j,v,f in raw:
   hull=ConvexHull(v)
   self.surf.append(v[hull.vertices])
  self.surface=np.vstack(self.surf)
  self.surface_node=np.repeat(self.node,list(map(len,self.surf)))
  self.ix=np.cumsum([0]+list(map(len,self.surf)))[:-1]
 def fk(self,q):
  q=np.atleast_2d(np.asarray(q,dtype=float))[:,-15:]
  if q.shape[1]!=15 or not np.all(np.isfinite(q)):raise ValueError('Expected joint angles or qpos in radians')
  d=Rotation.from_rotvec((q[:,:,None]*self.axes).reshape(-1,3)).as_matrix().reshape(-1,15,3,3)
  delta=self.anchors-np.einsum('bnij,nj->bni',d,self.anchors)
  R=np.empty((len(q),16,3,3));R[:,0]=np.eye(3)
  t=np.zeros((len(q),16,3))
  for i,a in enumerate(self.parents):
   R[:,i+1]=R[:,a]@d[:,i];t[:,i+1]=t[:,a]+np.einsum('bij,bj->bi',R[:,a],delta[:,i])
  return R,t
 def pairs(self,R,t,far=False,gap=0.):
  r=R[self.node]
  mid=np.einsum('nij,nj->ni',r,self.mid)+t[self.node];h=np.einsum('nij,nj->ni',np.abs(r),self.half)+.5*gap
  lo=mid-h;hi=mid+h
  ok=(self.far if far else self.active).copy()
  for i in range(3):
   k=lo[:,i,None]<=hi[None,:,i]
   ok&=k;ok&=k.T
  return np.nonzero(ok)
 def _check(self,R,t,far=False,q=None):
  self.result.contacts.clear()
  extra=[]
  if self.cache and q is not None:
   far=True
   for u,(left,right,regions)in zip(q,self.certs):
    if not left<=u<=right:
     far=False;extra=[];break
    if regions:
     for l,r,x,y in regions:
      if l<=u<=r:extra.append((x,y))
  a,b=self.pairs(R,t,far)
  trans=[fcl.Transform(r,o)for r,o in zip(R,t)]
  pairs=list(zip(a,b))+extra
  if self.groups and not extra:
   for obj_tr,f in zip(self.node_objects,trans):obj_tr.setTransform(f)
   keys=set(zip(self.node[a],self.node[b]))
   hits={(i,k)for i,k in keys if fcl.collide(self.node_objects[i],self.node_objects[k],self.request,self.result)}
   if not hits:return []
   pairs=[(x,y)for x,y in pairs if(self.node[x],self.node[y])in hits]
  for i in {j for ab in pairs for j in ab}:self.objects[i].setTransform(trans[self.node[i]])
  return [(self.names[x],self.names[y])for x,y in pairs if fcl.collide(self.objects[x],self.objects[y],self.request,self.result)]
 def contacts(self,q):
  R,t=self.fk(q);return self._check(R[0],t[0],q=np.asarray(q)[-15:])
 def clearance(self,rows,R=None,t=None):
  """Return N by component minimum CAD z values in millimetres for an infinite ground plane."""
  rows=np.atleast_2d(rows)
  if rows.shape[1]!=22:raise ValueError('Need root xyz and wxyz for ground')
  if R is None:R,t=self.fk(rows)
  up=Rotation.from_quat(np.roll(rows[:,3:7],-1,axis=1)).as_matrix()[:,2]
  local=np.einsum('bi,bnij->bnj',up,R)
  offset=1000*rows[:,2,None]+np.einsum('bi,bni->bn',up,t-self.origin)
  out=np.empty((len(rows),self.n))
  for j in range(16):
   ids=np.flatnonzero(self.node==j);pieces=[self.surf[i]for i in ids]
   v=np.vstack(pieces);ix=np.cumsum([0]+list(map(len,pieces)))[:-1]
   for begin in range(0,len(rows),256):
    sl=slice(begin,begin+256)
    z=local[sl,j]@v.T
    out[sl,ids]=np.minimum.reduceat(z,ix,axis=1)+offset[sl,j,None]
  return out
 def audit(self,rows,ground=True):
  rows=np.atleast_2d(np.asarray(rows,dtype=float))
  if rows.shape[1]not in(15,22)or not len(rows)or not np.isfinite(rows).all():raise ValueError('Expected N x 15 or N x 22 finite numbers')
  q=rows[:,-15:];R,t=self.fk(q);hits={};clashes=0
  for j,(u,r,y)in enumerate(zip(q,R,t)):
   h=self._check(r,y,q=u)
   if h:
    clashes+=1
    for a,b in h:hits.setdefault(a+' <> '+b,[]).append(j)
  over=np.rad2deg(np.maximum(0.,np.maximum(self.lim[:,0]-q,q-self.lim[:,1])))
  out=dict(count=len(rows),clashes=clashes,hits=hits,geometry_sha256=self.sig,interval_cache=self.cache,
    joint_order=self.joints,range_observed_deg=np.rad2deg(np.column_stack((q.min(0),q.max(0)))),
    over_limit_deg=over.max(0),outside_xml=int(np.count_nonzero(over.max(1)>1e-6)),
    max_joint_step_deg=float(np.max(np.abs(np.diff(np.rad2deg(q),axis=0)),initial=0)))
  if rows.shape[1]==22 and ground:
   ground_z=self.clearance(rows,R,t)
   by_object={}
   for j,k in enumerate(self.names):
    v=ground_z[:,j]
    if v.min()<2:
     by_object[k]=dict(min_z_mm=v.min(),frame=int(v.argmin()),below=int(np.sum(v<0)),below_2mm=int(np.sum(v< -2)))
   out.update(min_ground_mm=float(ground_z.min()),ground_near=by_object)
  return out

def load(path):
 if path.suffix=='.npz':
  with np.load(path,allow_pickle=False)as arc:return arc['qpos']
 if path.suffix=='.npy':return np.load(path,allow_pickle=False)
 raise ValueError('Expected .npy or .npz with qpos')
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('inputs',nargs='+',type=Path)
 p.add_argument('--xml',type=Path,default=D.parent/'simulation'/'balance.xml')
 p.add_argument('--stride',type=int,default=1);p.add_argument('--exact',action='store_true',help='Repeat every FCL call without interval pruning')
 p.add_argument('--no-ground',action='store_true');p.add_argument('-o','--output',type=Path,required=True)
 args=p.parse_args()
 if args.stride<1:raise ValueError('Stride must be positive')
 if args.output.resolve()in [x.resolve()for x in args.inputs]:raise ValueError('Output must differ from input')
 g=Guard(args.xml,exact=args.exact);print('CAD geometry',g.n,'interval cache',g.cache,flush=True)
 results={}
 for path in args.inputs:
  st=time.time();rows=load(path)
  if path.name in results:raise ValueError('Use distinct file names')
  d=g.audit(rows[::args.stride],ground=not args.no_ground)
  d.update(stride=args.stride,source_sha256=sha(path));results[path.name]=d
  print(path.name,d['count'],'poses,',d['clashes'],'hits,',list(d['hits'])[:3],'ground mm',d.get('min_ground_mm'),'time',round(time.time()-st,2),flush=True)
 dump(args.output,results)

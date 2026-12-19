"""Reposition whole ankle module, re-hull a single printable shin. CAD in millimetres, Z up."""
import sys, json, itertools, hashlib
from pathlib import Path
import numpy as np
import trimesh as tm
import manifold3d as md
from scipy.spatial.transform import Rotation
D=Path(__file__).resolve().parent
ROOT=D.parents[2]; AG=ROOT/'agile_hardware'; C=ROOT/'compact_small'; F=ROOT/'fit_42'
G=F/'training/cad_guard'
load=lambda p:json.loads(p.read_text())
def dump(p,obj):p.write_text(json.dumps(obj,indent=2,default=lambda t:t.tolist(),allow_nan=False)+'\n')
meta=load(G/'geometry.json');names=[c['name'] for c in meta['components']]
arr=np.load(G/'triangles.npz')
links=load(C/'outputs/frame/placement.json')['links']
def label(d,ax):return f'd{d:g}_x{ax:g}'
def loadpart(name):
 i=names.index(name)
 return tm.Trimesh(arr[f'v{i}'],arr[f'f{i}'])
def solid(m):
 a=md.Manifold(md.Mesh(m.vertices.astype('float32'),m.faces.astype('uint32')))
 assert a.status()==md.Error.NoError
 return a
def trimesh(m):
 q=m.to_mesh()
 return tm.Trimesh(q.vert_properties,q.tri_verts)
def pin(h,n,start,end,r):
 a=tm.geometry.align_vectors([0,0,1],n);a[:3,3]=h+start*n
 return md.Manifold.cylinder(end-start,r,r,48).transform(a[:3])
def box(c,size):return md.Manifold.cube(size,center=True).translate(c)
def motion(j,a):
 t=meta['joints'][j];R=Rotation.from_rotvec(np.radians(a)*np.array(t['axis'])).as_matrix()
 p=np.array(t['center']);return np.column_stack([R,p-R@p])
def build(d=10,ax=0,side='left'):
 p=D/label(d,ax);(p/'print').mkdir(exist_ok=True,parents=True)
 sign=1 if side=='left' else -1
 name=side+'_shin'
 shift=np.array([ax,-sign*d,0])
 ports=[]
 for i,q in enumerate(links[name]['ports']):
  v=shift*i
  ports.append((np.array(q['center'])+v,np.array(q['normal']),np.array(q['holes'])+v))
 a,b=[q[0] for q in ports]
 # Nominal interfaces. Preserve 3.48 mm bolt lands, 6.2 mm full tool paths.
 upper=box(a+[0,0,-3.71],[18.2,19.1,7.38])
 knee_end=box(a+[8.,0,-3.82],[3.,24.,7.5])
 lower=box(b+[4.01,0,0],[7.98,19.1,19.1])
 bridge=box([b[0]+5.,b[1]+sign*(d+13.1)*.35,a[2]-3.83],[9.,20,7.48])
 front=box(b+[11.,0,6.],[8.,22.,14.])
 A=md.Manifold.batch_hull([upper,knee_end,bridge])
 B=md.Manifold.batch_hull([lower,bridge,front])
 body=md.Manifold.batch_hull([A,B,box([b[0]-1.,a[1],a[2]-3.44],[12.,23.,6.8]),box([b[0]+8,b[1]+sign*3.,b[2]+17],[10,24.,7.])])
 # Spread the top of the web around the four knee bolt seats and thicken it between the ports.
 wing=box([a[0]+17,a[1]-sign*4.,a[2]-4.1],[20.,28.,8.1])
 body=md.Manifold.batch_hull([body,wing])
 # Splayed root, bias toward spare outboard room on the knee.
 arm1=box([a[0]+19.,a[1]-sign*7.7,a[2]-4.95],[22.,37.,9.8])
 arm2=box([a[0]+15.,a[1]+sign*11.65,a[2]-9.],[19.,7.6,17.9])
 body=md.Manifold.batch_hull([body,arm1,arm2])
 # Keep the full 3.48 mm bearing lands. Trim low toe-facing shelf to retain clearance at deep plantar motion.
 def trimbox(x,z):return box([b[0]+x+20.,b[1],b[2]+z-30.],[40.,100.,60.])
 body-=md.Manifold.batch_hull([trimbox(5.15,-5.3),trimbox(15.5,10.0)])
 body=body.trim_by_plane([0,0,-1],-(a[2]-.02))
 
 cap=box([a[0]+25.,a[1]-sign*8.,a[2]+.9],[22.,30.,4.6])
 body+=md.Manifold.batch_hull([arm1,cap])
 # Recess under-slung electronics and service access by exact sampling where the swept zones approach the blank.
 removes=[]
 for tag,ang in [(side+'_hip_pitch/F01_fixed_saddle',range(40,53,2)),(side+'_thigh',range(26,53,2)),(side+'_hip_pitch/fixed_'+('positive'if side=='left'else'negative')+'_port_heads',range(32,53,2)),(side+'_ankle/F02_moving_fork',range(-57,-34,2)),(side+'_ankle/F01_fixed_saddle',[0]),(side+'_ankle/fixed_hardware',[0]),(side+'_ankle/REF_SM30BL_case',[0])]:
  if tag not in names:
   print('not found',tag);continue
  obj=loadpart(tag)
  q=solid(obj)
  if 'thigh' in tag:q=q.hull()
  is_ankle='foot' in tag or 'ankle' in tag
  for a0 in ang:
   mat=motion(side+('_ankle' if is_ankle else '_knee'),a0*sign*(1 if is_ankle else -1))
   moved=q.transform(mat).translate(shift if is_ankle else [0]*3)
   if body.min_gap(moved,1)>.85:continue
   offsets=[u*.95*j for u in np.eye(3) for j in [-1,1]]
   if 'ankle/F01' in tag: offsets=[np.array([0,.4,0]),np.array([0,-.4,0]),np.array([0,0,.4]),np.array([.5,0,0])]
   if 'foot' in tag:offsets.extend(np.array([u,0,w])*.7 for u,w in itertools.product([-1,1],repeat=2))
   carve=md.Manifold.batch_boolean([moved]+[moved.translate(o)for o in offsets],md.OpType.Add)
   if 'ankle/F01' in tag or 'ankle/REF_SM30BL_case' in tag:
    carve=moved.minkowski_sum(md.Manifold.sphere(.63 if 'F01' in tag else .94,4))
   body=(body-carve).simplify(.025);removes.append([tag,a0])
 body+=box(a+[0,0,-1.76],[18.2,19.1,3.48])+box(b+[1.76,0,0],[3.48,19.1,19.1])
 cuts=[];seats=[];tools=[]
 for c,n,holes in ports:
  for h in holes:
   cuts+=[pin(h,n,-1,4,1.7)]
   tools+=[pin(h,n,3.49,100,3.1)]
   seats+=[pin(h,n,.025,3.48,3.25)-pin(h,n,0,4,1.7)]
 body-=md.Manifold.batch_boolean(cuts+tools,md.OpType.Add)
 pieces=sorted(body.decompose(),key=lambda v:-v.volume());body=pieces[0]
 lost=[max(0,(q-body).volume())for q in seats]
 assert max(lost)<.001,lost
 m=trimesh(body);path=p/(name+'.stl')
 m.export(path)
 m=tm.load(path)
 assert m.is_volume and m.body_count==1
 T=np.array(load(F/'revisions'/(name+'.json'))['local_to_print'])
 T[:3,:3]=np.diag([-1.,1.,-1.]);T[:3,3]=0.
 T[:3,3]=-m.copy().apply_transform(T).bounds[0]
 cut=m.copy().apply_transform(T)
 cut.export(p/'print'/path.name)
 assert tm.load(p/'print'/path.name).is_volume
 old=next(v for v in load(AG/'model/full.json')if v['name']==name)
 rec=dict(name=name,shift=shift,volume_mm3=m.volume,mass_g=old['mass_g']*m.volume/loadpart(name).volume,mass_method='scaled_from_sliced_volume',com_cad_mm=m.center_mass,unit_inertia_m2=m.moment_inertia/m.volume*1e-6,T=T,ports=ports,loss_mm3=lost,cuts=removes,bounds=m.bounds,sha256=hashlib.sha256(path.read_bytes()).hexdigest())
 dump(p/(name+'.json'),rec)
 print(name,d,ax,'volume',round(m.volume,2),'estimated g',round(rec['mass_g'],2),'com',m.center_mass.round(1),'carves',len(removes),flush=True)
if __name__=='__main__':
 for s in ['left','right']:build(*map(float,sys.argv[1:3]),s)

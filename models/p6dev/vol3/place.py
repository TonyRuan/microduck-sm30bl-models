"""Compare candidate assembly STL, with the baseline XML transforms and all hardware, in memory."""
import numpy as np, trimesh as tr,manifold3d as md
from pathlib import Path
import json,sys,time,hashlib,itertools,os
from scipy.spatial.transform import Rotation
from xml.etree import ElementTree as ET
from collections import Counter
D=Path(__file__).resolve().parent;O=D.parent/'alltop';F=O/'P6G_FDM';G=O/'P6G_Sim/P6';S=G/'simulation'
sys.path.insert(0,str(G/'geom'))
from cadcheck import Guard,fcl,make,stl
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
read=lambda f:json.loads(f.read_text())
def save(f,d):f.write_text(json.dumps(d,indent=1,ensure_ascii=False,allow_nan=False,default=lambda a:a.tolist()))
def parts():
 out={f.stem:f for subset in ['upper','core','limbs','skin'] for f in (D/subset/'cad').glob('*.stl') if (F/'print'/f.name).exists()}
 out['body_L']=D/'skin/alt/cad/body_L.stl'
 return out
def original(k):
 xml=ET.parse(S/'seat.xml')
 f=S/xml.find(f'.//mesh[@name="{k}"]').get('file')
 m=tr.load(f)
 if 'P6G/' in str(f):m.apply_transform(np.array(read(O/'neck/summary.json')[k]['print_to_assembly']))
 return m
def setup(files):
 g=Guard(S/'seat.xml',exact=True);doc=ET.parse(S/'seat.xml')
 orig=g.objects.copy();old=g.raw.copy();oldmid=g.mid.copy();oldhalf=g.half.copy()
 index={};keys=[];mapping={}
 for i,(n,b,v,f)in enumerate(g.raw):
  k=n.split('/')[-1];keys.append(k)
  if k not in files:continue
  item=doc.find(f".//geom[@name='vis_{n.replace('/','__')}']")
  assert item is not None and item.get('mesh')==k,(n,k)
  if k not in mapping:
   om=doc.find(f".//mesh[@name='{k}']").get('file')
   v0=stl(S/om)[0];v1,f1=stl(files[k]);trans=np.eye(4)
   if 'P6G/' in om:trans=np.linalg.inv(np.array(read(O/'neck/summary.json')[k]['print_to_assembly']))
   v1=v1@trans[:3,:3].T+trans[:3,3]
   assert np.max(abs(v0.mean(0)-v1.mean(0)))<87,(k,om)
   assert abs((v0.max(0)+v0.min(0)-v1.min(0)-v1.max(0))*.5).max()<6,(k,om,v0.min(0),v1.min(0))
   mapping[k]=(v0,v1,f1)
  v0,v1,f1=mapping[k]
  M=Rotation.from_quat(np.roll(np.fromstring(item.get('quat'),sep=' '),-1)).as_matrix()
  T=v[0]-M@v0[0];assert np.allclose(v0@M.T+T,v,atol=.00002)
  vv=v1@M.T+T;index[i]=k
  g.objects[i]=make(vv,f1);g.raw[i]=(n,b,vv,f1);g.mid[i]=(vv.min(0)+vv.max(0))/2;g.half[i]=np.ptp(vv,axis=0)/2
 assert set(files)==set(index.values()),set(files)-set(index.values())
 g.keys=keys;g.changed=index;g.old=old;g.orig=orig;g.oldmid=oldmid;g.oldhalf=oldhalf
 return g
def coll(a,b):return fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult())
def screen(g):
 cache={}
 def vol(i,j,new):
  def s(i):
   key=(i,new)
   if key not in cache:
    n,b,v,f=(g.raw if new else g.old)[i]
    p=tr.Trimesh(v,f);x=md.Manifold(md.Mesh64(np.array(p.vertices,order='C'),np.array(p.faces,dtype='uint64',order='C')))
    cache[key]=x if x.status()==md.Error.NoError else None
   return cache[key]
  a=s(i);b=s(j)
  if a is None or b is None:return None
  return (a^b).volume()
 out={};added={};tests=0
 for i in range(g.n):
  for j in range(i):
   if i not in g.changed and j not in g.changed:continue
   if (abs(g.mid[i]-g.mid[j])>g.half[i]+g.half[j]+1e-6).any():continue
   tests+=1
   if not coll(g.objects[i],g.objects[j]):continue
   show=g.names[i]+' <> '+g.names[j]
   before=bool(coll(g.orig[i],g.orig[j]));aa=vol(i,j,False);bb=vol(i,j,True)
   out[show]=[before,aa,bb]
   if (aa is not None and bb is not None and bb>aa+.003)or(not before and (bb is None or bb>.003)):added[show]=out[show]
 return dict(tests=tests,changed=len(g.changed),intersected=out,extra=added)
def motions(g,seq):
 # Compare each identical pose. Adjacent intentional stops are kept in counts.
 cnt=Counter();new=Counter();other=Counter();tests=0
 req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
 active=g.active.copy();changed=np.isin(np.arange(g.n),list(g.changed))
 active &= changed[:,None]|changed[None,:];ii,jj=np.nonzero(active)
 examples={}
 for i0 in range(0,len(seq),128):
  batch=seq[i0:i0+128];R,t=g.fk(batch)
  for q,r,x in zip(batch,R,t):
   a,b=g.pairs(r,x)
   ca=changed[a]|changed[b];a=a[ca];b=b[ca]
   frame=[fcl.Transform(rr,xx)for rr,xx in zip(r,x)]
   tests+=len(a)
   for i in np.unique(np.r_[a,b]):
    g.objects[i].setTransform(frame[g.node[i]])
   for i,j in zip(a,b):
    if not fcl.collide(g.objects[i],g.objects[j],req,fcl.CollisionResult()):continue
    nm=g.names[i]+' <> '+g.names[j];cnt[nm]+=1
    for l in (i,j):g.orig[l].setTransform(frame[g.node[l]])
    if not coll(g.orig[i],g.orig[j]):
     new[nm]+=1;examples.setdefault(nm,np.rad2deg(q).round(4).tolist())
 return dict(samples=len(seq),tested=int(tests),contacts=dict(cnt),added=dict(new),examples=examples)
def run(files,out,kind):
 g=setup(files)
 v=screen(g);v['cad']={k:sha(f) for k,f in files.items()}
 print('zero',v['changed'],v['tests'],len(v['extra']),str(v['extra'])[:1200],flush=True)
 save(D/(out+'.json'),v)
 if kind:
  if kind=='axes':seq=np.vstack([np.eye(15)[i,None,:]*np.linspace(a,b,31)[:,None] for i,(a,b)in enumerate(g.lim)])
  elif kind=='poses':seq=np.vstack([np.load(p)['qpos'][::100,-15:]for p in sorted((G.parent/'out/nominal_new').glob('*.npz'))])
  elif kind=='coupled':
   seq=np.vstack([np.array([np.eye(15)[j]*a+np.eye(15)[j+1]*b for a in np.linspace(*g.lim[j],17)for b in np.linspace(*g.lim[j+1],17)])for j in [0,1,3,5,6,7,8,10,11,13]])
  v[kind]=motions(g,seq);save(D/(out+'.json'),v)
  print(kind,len(seq),v[kind]['tested'],str(v[kind]['added'])[:680],flush=True)
if __name__=='__main__':run(parts(),sys.argv[1],sys.argv[2]if len(sys.argv)>2 else '')

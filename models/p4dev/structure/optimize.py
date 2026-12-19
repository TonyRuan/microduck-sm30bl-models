from base import *
import hashlib,subprocess
from scipy.spatial import cKDTree
from scipy.ndimage import label
wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def sliceone(p,k):
 out=D/p/f'{k}_slice.json';src=out.parent/'print'/f'{k}.stl'
 pf='grid35'if k=='trunk'else 'hip67'
 if out.is_file() and read(out)['sha256']==sha(src):return read(out)
 z=subprocess.run(['node',str(R/'p3dev/main/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,pf,str(src.parent)],capture_output=True,text=True)
 if z.returncode:raise RuntimeError(z.stderr[-500:])
 v=json.loads(z.stdout);assert v['sha256']==sha(src);save(out,v)
 return v
def normalize(n):
 n=np.array(n);return n/np.linalg.norm(n)
def cuts(k,p):
 if isinstance(p, str):
  s=1 if k.startswith('left')else -1
  specs=read(D/'trial'/f'{k}_opt.json')
  if k=='trunk':
   rows=[((4,0,-3),-198.),((-1,-1,0),72.),((-1,1,0),72.),((-3,0,4),989.)]
  elif k.endswith('yaw_roll'):
   rows=[((1,0,0),24.95),((1,-3*s,-2),-357.95)]
  else:
   rows=[(specs[0]['v'],specs[0]['d'])]
   if p=='D':rows += [(specs[2]['v'],specs[2]['d'])]
  for n,d in rows:yield tuple(-np.array(n)),-d
  return
 if k=='trunk':
  cx,delta,angle=p
  for sign in (-1,1):
   yield (.62,-sign,0),-cx
  yield (-angle,0,1),delta-angle*55
 else:
  x0,tilt,y0=p;s=1 if k.startswith('left')else -1
  yield (-1,s*tilt,0),-x0+y0*tilt
def candidate(name,k,p):
 root=D/name;material=stock(k);ini=shape(material);body=ini
 for n,d in cuts(k,p):
  new=body.trim_by_plane(normalize(n),d/np.linalg.norm(n))
  bits=sorted(new.decompose(),key=lambda b:-b.volume())
  body=bits[0]
  if len(bits)>1:print('islands',name,k,[b.volume()for b in bits[1:5]])
 body=body.simplify(0.000035)
 o=asmesh(body);changed=[]
 for sub in ('cad','print'):(root/sub).mkdir(exist_ok=True,parents=True)
 cad=root/'cad'/f'{k}.stl';printfile=root/'print'/f'{k}.stl'
 o.export(cad);o=tm.load(cad)
 if not o.is_volume or o.body_count!=1:raise ValueError('cad')
 b=shape(o);loss=[];entry=[]
 for v in layout[k]['ports']:
  for h in v['holes']:
   h=np.array(h);n=np.array(v['normal'])
   land=pin(4.3,h,n,.01,3.49)
   loss.append(float((ini^land).volume()-(b^land).volume()))
   pin0=pin(2.85,h,n,5.15,120)
   entry.append(float((b^pin0).volume()))
 ext=(b-ini).volume()
 assert abs(ext)<.1 and np.max(np.abs(loss))<.001 and np.max(np.abs(entry))<.001,(ext,loss,entry)
 t=print_tf(k);prt=o.copy().apply_transform(t);t[:3,3]-=prt.bounds[0];prt.apply_translation(-prt.bounds[0]);prt.export(printfile)
 prt=tm.load(printfile);assert prt.is_volume and prt.body_count==1
 delta=cKDTree(prt.vertices).query(tm.transform_points(o.vertices,t))[0].max()
 assert delta<.00005
 stats=sliceone(name,k);old=read(P/'checks/slicing'/f'{k}.json')
 info=dict(key=k,cuts=list(cuts(k,p)),params=p,cad_sha256=sha(cad),print_sha256=sha(printfile),stock_sha256=sha(source(k)),
  stock_volume_mm3=material.volume,new_volume_mm3=o.volume,excess_mm3=ext,port_loss_mm3=loss,entry_mm3=entry,
  print_transform_mm=t,cad_to_print_error_mm=delta,com_cad_mm=o.center_mass,unit_inertia_m2=o.moment_inertia/o.volume*1.e-6,
  mass_g=stats['mass'],old_mass_g=old['mass'],saved_g=old['mass']-stats['mass'],net_percent=100*(1-stats['mass']/old['mass']),stock_first=old['first'],new_first=stats['first'],skips=stats['skips'])
 save(root/f'{k}.json',info)
 print(k,p,'saved',round(info['saved_g'],2),'%',round(info['net_percent'],2),stats['first'],stats['skips'],flush=True)
 return info
prototypes={"D":["D"]*3,"E":["E"]*3,'A':[(63.35,136,.46),(22.05,0,20),(41.2,0,60)],'B':[(63.10,138,.52),(21.25,0,20),(40.1,0,60)],'C':[(65.75,134,.38),(23.5,0,20),(42.6,0,60)]}
if __name__=='__main__':
 import fea
 for i in [int(i)for i in sys.argv[2:]]or range(5):
  k=keys[i];name=sys.argv[1];p=prototypes[name][(0,1,2,1,2)[i]]
  try:
   v=candidate(name,k,p)
   fea.run(k,1.8,name)
  except Exception as e:print('ERROR',k,e,flush=True)

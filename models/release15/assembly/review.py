"""Assembly-space path and fastener check. Reuses the historical sequence with the physical CAD substituted."""
from pathlib import Path
import sys,json,hashlib,os
D=Path(__file__).resolve().parent
BASE=D.parents[1]
sys.path.insert(0,str(BASE/'fit_42/checks'))
from joined import *
from entry import hits,swept_cylinder
AH=BASE/'agile_hardware'
files={k:AH/g/'cad'/(k+'.stl')for g in ('head','joint','frame')for k in read(AH/g/'mass.json')}
files.update(face=AH/'model/face.stl',head_L=BASE/'form15/chin/cad/head_L.stl',head_R=BASE/'form15/chin/cad/head_R.stl')
files.update({k:D.parent/'cad'/(k+'.stl')for k in ('left_foot','right_foot','trunk')})
files.update({k:D/'shins2/cad'/(k+'.stl')for k in ('left_shin','right_shin')})
files.update({k:D/'bridges/cad'/(k+'.stl')for k in ('left_roll_pitch','right_roll_pitch','head_yaw_roll')})
offset=os.getenv('HIP')
if offset:files['trunk']=Path(offset).resolve()
parts={q['name']:q for q in read(BASE/'fit_42/assembly/parts.json')}
def init():
 st=FinalBench()
 for i,k in enumerate(st.names):
  n=k.split('/')[-1]
  if n in files:
   m=trimesh.load_mesh(files[n])
   T=np.array(parts[k.replace('skin/','').replace('/','__')]['matrix'])
   assert m.is_volume,n
   s=solid(m.apply_transform(T))
   assert s.status()==md.Error.NoError,(n,s.status())
   st.replace(i,s)
 return st
def inspect(st,ids,shape):
 m=as_mesh(shape)
 p=component(m.vertices,m.faces)
 ids=ids[np.all(np.minimum(st.high[ids],m.bounds[1])-np.maximum(st.low[ids],m.bounds[0])>.0001,axis=1)]
 out={}
 for j in ids:
  if fcl.collide(p,st.solids[j],fcl.CollisionRequest(),fcl.CollisionResult()):
   v=(shape^st.body(j)).volume()
   if v>.0001:out[st.names[j]]=round(v,6)
 return out
def fasteners(st,row):
 k=row['seq'];idx=st.members(row['moving']+row['fixed'])
 r=[]
 if k<=36:
  spec=portspec[row['receiver'],row['joint']]
  for q,(item,xyz) in enumerate(zip(st.check_bolt(row),spec['holes'])):
   p=np.array(xyz);n=np.array(spec['normal'])
   item.update(point=p.tolist(),axis=n.tolist())
   item.update(shaft_head_axis=inspect(st,idx,pin(1.50,p,n,-4.50,13.50)),driver_40=inspect(st,idx,pin(1.16,p,n,5.16,45.16)))
   if item['side']:
    off=item['side']['above_seat_mm'];item['shaft_extended']=inspect(st,idx,pin(1.50,p,n,-4.50,3.5+off+8))
    item['head_extended']=inspect(st,idx,pin(2.85,p,n,3.505,3.5+off+9.65))
   if not item['long_approach']:
    item['shaft_extended']=inspect(st,idx,pin(1.5,p,n,3.51,120))
   r.append(item)
 if k in (33,370):
  t=read(OUT/'tray/tray.json')
  for side in (1,-1):
   for a,(x,z) in enumerate(t['holes_XZ_mm'] if k==33 else [(130.,369.642624),(130.,392.842624)]):
    if k==33:
     p=np.array([x,side*t['tab_mating_plane_abs_y_mm'],z]);n=np.array([0.,side,0]);low,high=-8.,6.
    else:
     p=np.array([x,side*49.6,z]);n=np.array([1.,0.,0.]);low,high=-4.64,3.36
    r.append(dict(seq=k,hole=1+len(r),cover=True,point=p.tolist(),axis=n.tolist(),shaft=inspect(st,idx,pin(1.5,p,n,low,120)),head=inspect(st,idx,pin(2.85,p,n,high+.006,120))))
 return r
def label2(k):return {5:6,6:5,310:'31A',370:37}.get(k,k)
def run(fn,num=None):
 st=init();print('ready',flush=True)
 steps=[];bolts=[];angle=0
 for row in assembled():
  k=row['seq']
  if k>370:break
  if num is None or k in num:
   if row.get('mouth_deg',0.)!=angle:angle=row.get('mouth_deg',0.);st.open_bill(angle)
   if not row.get('lock_only'):
    if k in (30,31):
     from curves import fast,path2
     row.update(path2(-1 if k==30 else 1,fast))
    info=st.test(row,.04 if k in (30,31) else .05)
    info['step']=label2(k);steps.append(info)
    print(k,info['end_mm'],info['poses'],round(info['peak_mm3'],7),list(info['collisions'])[:5],flush=True)
   for v in fasteners(st,row):
    v['step']=label2(k)
    if any(v.get(x) for x in ['head','shaft','shaft_extended','head_extended','driver','driver_40','long_approach']):print('REVIEW',v,flush=True)
    bolts.append(v)
  st.ready.add(k)
  (D/f'{fn}.json').write_text(json.dumps(dict(steps=steps,bolts=bolts,sources={n:hashlib.sha256(p.read_bytes()).hexdigest()for n,p in files.items()}),indent=2))
if __name__=='__main__':run(sys.argv[1],list(map(int,sys.argv[2:]))or None)

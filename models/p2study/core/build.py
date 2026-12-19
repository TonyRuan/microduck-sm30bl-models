from pathlib import Path
import numpy as np, json, os,sys,xml.etree.ElementTree as ET,copy,shutil
D=Path(__file__).resolve().parent;R=D.parents[1];P=R/'release15/MicroDuck_SM30BL_P1';S=P/'simulation';L=D.parent/'layout';O=D/'models';O.mkdir(exist_ok=True)
read=lambda f:json.loads(f.read_text())
def save(f,v):f.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False,default=lambda v:v.tolist())+'\n')
def vec(v):return ' '.join(map(str,v))
def pos(o):return np.fromstring(o.get('pos'),sep=' ')
def create(label,name=None,basis='balance',soft=2,extra=1):
 import trimesh as tm
 folder=L/label
 dest=name or label
 masses=read(P/'checks/mass.json')
 root=ET.parse(S/(basis+'.xml'))
 root.getroot().set('model','P2_trial_'+dest)
 for asset in root.findall('asset/mesh'):asset.set('file',os.path.relpath(S/asset.get('file'),O))
 for side,sg in [('left',1),('right',-1)]:
  k=side+'_foot';row=read(folder/'check'/(k+'.json'))
  geom=root.find(f'.//geom[@name="vis_{k}"]');anchor=-pos(geom)*1e3
  cad=folder/'cad'/(k+'.stl')
  mesh=tm.load(cad).apply_translation(-anchor)
  h=row['height'];delta=(40.047952-h)*.001
  # conservative collision proxy above contact samples, 4 mm up from sole or thin-plate fraction
  hull=mesh.slice_plane([0,0,-h+min(4,(h-24)*.54)],[0,0,1]).convex_hull
  shell=O/(dest+'_'+k+'_shell.stl');hull.export(shell)
  root.find('asset/mesh[@name="'+k+'_shell"]').set('file',shell.name)
  root.find('asset/mesh[@name="'+k+'"]').set('file',os.path.relpath(cad,O))
  body=side+'_ankle_link'
  item=next(v for v in masses if v['key']==k)
  for j in ['mass_g','com_cad_mm','unit_inertia_m2']:item[j]=row[j]
  parts=[x for x in masses if x['body']==body];ms=np.array([x['mass_g'] for x in parts])*.001
  centers=np.array([x['com_cad_mm']for x in parts])*.001;c=ms@centers/ms.sum()
  J=sum(w*(np.array(x['unit_inertia_m2'])+np.eye(3)*((v-c)@(v-c))-np.outer(v-c,v-c)) for w,v,x in zip(ms,centers,parts))
  b=root.find(f'.//body[@name="{body}"]')
  i=b.find('inertial');i.set('mass',str(ms.sum()));i.set('pos',vec(c-anchor*.001));i.set('fullinertia',vec(J[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
  points=np.array(row['bottom_mm']);assert len(points)==48
  st=b.find('site');v=pos(st);v[2]=-h*.001
  dy=np.mean([points[j,1]-pos(b.find(f'geom[@name="{side}_sole_{j:02d}"]'))[1]*1e3 for j in range(48)])
  v[1]+=dy*.001;st.set('pos',vec(v))
  # Add explicit points at crease/boundary on both sides. Current perimeter vertices run cyclically.
  added=[]
  if row['up'] and extra:
   from scipy.spatial import ConvexHull
   pp=points[ConvexHull(points[:,:2]).vertices]
   for x in [-row['edge']]:
    for a,c in zip(pp,np.roll(pp,1,axis=0)):
     if (a[0]-x)*(c[0]-x)<0:
      u=a+(c-a)*(x-a[0])/(c[0]-a[0]);u[2]=-h
      if min(np.linalg.norm(points[:,:2]-u[:2],axis=1))>.45:added.append(u)
  for j,v in enumerate(list(points)+added):
   obj=b.find(f'geom[@name="{side}_sole_{j:02d}"]')
   if obj is None:obj=copy.deepcopy(b.find(f'geom[@name="{side}_sole_00"]'));obj.set('name',f'{side}_sole_{j:02d}');b.append(obj)
   obj.set('pos',vec((v+np.array([0,0,.25]))*.001))
   if soft!=2:obj.set('solref',f'{soft*.001} 1')
  if side=='left':
   key=root.find('.//key')
   q=np.fromstring(key.get('qpos'),sep=' ');q[2]-=delta;key.set('qpos',vec(q))
 save(O/(dest+'_mass.json'),masses)
 root.write(O/(dest+'.xml'),encoding='utf-8',xml_declaration=True)
def trim(dest):
 import mujoco as mj
 path=O/(dest+'.xml');m=mj.MjModel.from_xml_path(str(path));d=mj.MjData(m)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=d.site_xpos[1:,1]+np.array([-1,1])*.0097
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 assert min((a.dist for a in d.contact),default=0)>-1.e-5
 xml=ET.parse(path);xml.find('.//key').set('ctrl',vec(d.qpos[7:]+hold.round(5)/m.actuator_gainprm[:,0]));xml.write(path,encoding='utf-8',xml_declaration=True)
 print(dest,m.body_mass.sum(),cm,hold[:5],d.ncon)
if __name__=='__main__':
 for k in sys.argv[2:]:globals()[sys.argv[1]](k)

import sys; from pathlib import Path; ROOT=Path(__file__).resolve().parent;sys.path.insert(0,str(ROOT.parents[1]/"p2study/layout"))
from geometry import *
import csv
import manifold3d as md
import hashlib
from shapely.geometry import Point,Polygon
D0=ROOT/'accepted';P0=D/'m0';P1=ROOT/'m27_x0'
def man(m):return md.Manifold(md.Mesh64(np.asarray(m.vertices,dtype=float),np.asarray(m.faces,dtype=np.uint64)))
def pin(p,n,r,l,h):
 n=np.asarray(n);T=tm.geometry.align_vectors([0,0,1],n);T[:3,3]=p+l*n
 return md.Manifold.cylinder(h-l,r,r,96).transform(T[:3])
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def meanseats(m,p,n):
 r=pin(p,n,3.25,.025,3.48)-pin(p,n,1.72,0,4.)
 return dict(land_deficit_mm3=max(0,(r-m).volume()),hole_intrusion_mm3=max(0,(m^pin(p,n,1.68,0,3.5)).volume()),driver_mm3=max(0,(m^pin(p,n,3.05,3.51,120.)).volume()))
def verify(s):
 c=center('ankle',s);y=-29.1 if s=='left'else 29.1;src=P0/'cad'/(s+'_foot.stl');leg=P1/(s+'_shin.stl')
 ref=load(P0/'check'/(s+'_foot.json'));q=load(P1/(s+'_shin.json'))
 assert sha(src)==ref['cad_sha256'] and sha(P0/'print'/src.name)==ref['sha256']
 assert sha(leg)==q['sha256'] and sha(P1/'print'/leg.name)==q['print_sha256']
 a=tm.load(src);b=tm.load(leg)
 M,N=man(a),man(b)
 data=dict(foot_cad=sha(src),shin_cad=sha(leg),foot_print=ref['sha256'],shin_print=q['print_sha256'],masses_g=[ref['mass_g'],q['mass_g']])
 scores=[]
 for _,n,holes in q['ports']:
  for h in holes:scores.append(meanseats(N,np.array(h),np.array(n)))
 data['shin']=scores
 fl=Polygon(np.array(ref['bottom_mm'])[:,:2]);stats=[]
 for x0,y0 in itertools.product([-5.,5.],[-6.,6.]):
  p=c+np.array([x0,y+y0,-24]);t=meanseats(M,p,[0,0,-1])
  t.update(ligament_mm=fl.exterior.distance(Point(x0,y+y0))-3.3)
  stats.append(t)
 data['plate']=stats
 assert max(max(w[z]for z in ['land_deficit_mm3','hole_intrusion_mm3','driver_mm3']) for w in scores+stats)<.001,(s,scores,stats)
 vec=np.array(q['shift']);meshes=loadparts(s);ank={},{};out=[]
 for k,(m,link)in meshes.items():
  if k=='foot' or k=='shin' or not k.startswith(('ankle/','knee/','hip_pitch/')) and k!='thigh':continue
  if k.startswith('ankle/'):m.apply_translation(vec)
  if link=='knee':
   o1=obj(b);o2=obj(m)
   out.append(dict(name=k,link=link,min_gap_mm=measure(o1,o2)[0]))
  elif link in ['hip_pitch','ankle']:
   o1=obj(b);o2=obj(m)
   v,lo,hi=(c+vec,-10,16)if link=='ankle'else(center('knee',s),-53,-7)
   g0=min((measure(o1,o2,phi=a0,x0=v)[0],a0) for a0 in np.arange(lo,hi+.001,.25))
   out.append(dict(name=k,link=link,min_gap_mm=g0[0],at_left_equivalent_deg=g0[1]))
 o1=obj(b);o2=obj(a.apply_translation(vec))
 g0=min((measure(o1,o2,phi=a0,x0=c+vec)[0],a0)for a0 in np.arange(-10,16.001,.25))
 out.append(dict(name='foot',link='ankle',min_gap_mm=g0[0],at_left_equivalent_deg=g0[1]))
 data['shin_min']=out
 save(D0/(s+'_local.json'),data)
 print(s,'stats',min(z['ligament_mm']for z in stats),sorted([(round(p['min_gap_mm'],4),p['name']) for p in out])[:12],flush=True)
def footcheck():
 import importlib.util
 spec=importlib.util.spec_from_file_location('aux',D/'check.py');aux=importlib.util.module_from_spec(spec);spec.loader.exec_module(aux)
 aux.save=lambda fname,data:save(D0/Path(fname).name,data)
 for s in ['left','right']:aux.run('m0',s)
def lateral():
 a=load(D0/'assembly.json')
 with (D0/'膝部侧向送钉.csv').open('w',encoding='utf-8-sig',newline='')as f:
  w=csv.writer(f);w.writerow(['装配步骤','孔号','孔中心装配坐标 mm','沿孔轴外法线','侧向送入单位向量（沿此方向送至孔口）','螺钉尖端高出孔口 mm'])
  st=lambda a:' '.join('%.5f'%x for x in a)
  for b in a['bolts']:
   if not b.get('side'):continue
   v=np.array(b['side']['outward'])
   w.writerow([b['step'],b['hole'],st(b['point']),st(b['axis']),st(-v/np.linalg.norm(v)),b['side']['above_seat_mm']])
if __name__=='__main__':
 lateral()
 for s in ['left','right']:verify(s)
 footcheck()

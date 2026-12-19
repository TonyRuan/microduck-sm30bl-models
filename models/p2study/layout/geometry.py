import trimesh as tm, fcl, json,numpy as np, sys,itertools
from pathlib import Path
D=Path(__file__).resolve().parent
R=D.parents[1];P=R/'release15/MicroDuck_SM30BL_P1'
load=lambda p:json.loads(p.read_text())
def save(n,x): (D/n).write_text(json.dumps(x,ensure_ascii=False,indent=2,default=lambda a:a.tolist())+'\n')
path=R/'fit_42/training'
geo=load(path/'cad_guard/geometry.json');j=geo['joints']
parts={p['name']:p for p in load(R/'fit_42/assembly/parts.json')}
def loadparts(s='left'):
 names={}
 with np.load(path/'cad_guard/triangles.npz')as src:
  for i,v in enumerate(geo['components']):
   k=v['name'];b=k.split('/')[-1];f=P/'simulation/assets'/(b+'.stl')
   if not (k.startswith(s+'_')or k=='skin/'+s+'_foot'):continue
   if f.exists()and k.replace('skin/','').replace('/','__')in parts:
    mesh=tm.load(f).apply_transform(parts[k.replace('skin/','').replace('/','__')]['matrix'])
   else:mesh=tm.Trimesh(src[f'v{i}'], src[f'f{i}'],process=False)
   names[k.removeprefix(s+'_').replace('skin/'+s+'_foot','foot')]=mesh,v['motion'].removeprefix(s+'_')if v['motion']else 'torso'
 return names
def rot(Y=0):
 c,s=np.cos(np.radians(Y)),np.sin(np.radians(Y))
 return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def obj(m):
 b=fcl.BVHModel();b.beginModel(len(m.vertices),len(m.faces));b.addSubModel(np.asarray(m.vertices),np.asarray(m.faces,np.int32));b.endModel()
 return fcl.CollisionObject(b)
def gather(d,condition):return tm.util.concatenate([v for k,(v,q)in d.items() if condition(k,q)])
def center(a,s='left'):return np.array(j[s+'_'+a]['center'])
def measure(m,n,delta=np.zeros(3),phi=0,x0=np.zeros(3)):
 M=rot(phi);n.setTransform(fcl.Transform(M,delta+x0-M@x0))
 r=fcl.DistanceResult();v=fcl.distance(m,n,fcl.DistanceRequest(enable_nearest_points=True),r)
 return v,np.array(r.nearest_points)
def test(side='left'):
 d=loadparts(side)
 mov=gather(d,lambda k,q:k.startswith('ankle/') and q=='ankle'and k.split('/')[1]not in ['REF_SM30BL_shaft','REF_5x3p2x8_sleeve'])
 fix=gather(d,lambda k,q:k.startswith('ankle/')and q=='knee'and k.split('/')[1]not in ['REF_MR105ZZ'])
 others=gather(d,lambda k,q:k.startswith(('hip_pitch/','knee/')) and q=='hip_pitch'or k=='thigh')
 knee=gather(d,lambda k,q:k.startswith('knee/')and q=='knee')
 origin=center('ankle',side);kc=center('knee',side);M,N,L,K=map(obj,[mov,fix,others,knee]);foot=obj(d['foot'][0])
 a=[]
 for r in [-120,-105,-90,-80,-70,-60,-45,-30,-15,0,15,30,45,60,75,90,105,120]:
  qs=np.arange(-10,16.01,2)
  z=min(((fix.vertices-origin)@rot(r-q).T)[:,2].min()for q in qs)
  gap=min(measure(M,N,phi=r-q,x0=origin)[0]for q in qs)
  fg=min(measure(foot,N,phi=r-q,x0=origin)[0]for q in qs)
  print(r,round(z,2),round(gap,3),round(fg,3))
  a.append([r,z,gap,fg])
 save('self_'+side+'.json',a)
 if side=='left':
  for k,(v,q)in d.items():
   if k.startswith('ankle/'):print(k,q,(v.bounds-origin).round(2).tolist())
if __name__=='__main__':test()

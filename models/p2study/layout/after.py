from narrow import *
from finalpath import group,trial,probe
def fit(d,side,foot='l8'):
 p=D/('d%d_x0'%d);k=side+'_shin';v=load(p/(k+'.json'));s=1 if side=='left'else -1
 vec=np.array(v['shift']);leg=tm.load(p/(k+'.stl'))
 kne=group(side,'knee',[0,0,0]);ank=group(side,'ankle',vec)
 fixed=ank+[(n,make.loadpart(n).apply_translation(vec))for n in make.names if n.startswith(side+'_ankle/fixed_')and '_port_'in n]
 a=[(k,leg)];b=[x for x in kne if '_port_' not in x[0]]
 # translated sole; l8 test applies ONLY when ankle itself is unchanged.
 plate=tm.load(D/foot/'cad'/(side+'_foot.stl')).apply_translation(vec)
 z=make.load(make.C/'outputs/frame/placement.json')['skin_ports'][side+'_foot']
 rows=[]
 for tag,A,B,vect,port in [('knee',a,b,[0,0,-1],v['ports'][0]),('ankle',a+kne,ank,[.01,0,1],v['ports'][1]),('foot',[(side+'_foot',plate)],fixed+kne+a,[0,0,-1],[0,z['normal'],np.array(z['holes'])+vec])]:
  rec=trial(A,B,vect,.04)
  chk=probe(A+B,np.array(port[2]),np.array(port[1]))
  rows.append(dict(tag=tag,trial=rec,tools=chk))
 # Check all neighboring moving modules in P1 angular envelope.
 data=loadparts(side);obj1=obj(leg);near=[]
 for n,(mm,q)in data.items():
  if q not in ['hip_pitch','ankle']:continue
  if q=='ankle':
   m=mm.apply_translation(vec) if n!='foot' else plate
   c=center('ankle',side)+vec;lo,hi=-10,16
  else:
   m=mm;c=center('knee',side);lo,hi=-53,-7
  obj2=obj(m)
  test=[]
  for a0 in np.arange(lo,hi+.01,.5):
   g=measure(obj1,obj2,phi=a0,x0=c)[0]
   test.append((g,a0))
  g,a0=min(test);near.append(dict(name=n,gap=g,at_deg=a0))
 nearest=min(near,key=lambda z:z['gap'])
 print(d,side,[(r['tag'],r['trial']['hit'],r['tools']) for r in rows],nearest)
 save(str(p/(side+'_path.json')),dict(rows=rows,near=near))
if __name__=='__main__':
 for d in sys.argv[1:]:
  for s in ['left','right']:fit(int(d),s,'l0')

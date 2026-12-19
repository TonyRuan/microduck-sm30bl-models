from construct import *
from quick import setup
sys.path.insert(0,str(R/'fit_42/print/audit'))
from open_heads import pin,ports
fresh=setup()
cad=tm.load(D/'cad/trunk.stl');pr=tm.load(D/'print/trunk.stl')
now=shape(cad);orig=shape(stock)
report={}
t=np.array(json.loads((D/'trunk.json').read_text())['local_to_print'])
from scipy.spatial import cKDTree
report['normalization_mm']=max(cKDTree(pr.vertices).query(tm.transform_points(cad.vertices,t))[0])
report['orientation_det']=np.linalg.det(t[:3,:3])
report['cad_print']=[dict(watertight=m.is_volume,positive=bool(m.volume>0),count=m.body_count,euler=m.euler_number,degenerate=int((~m.nondegenerate_faces()).sum()),area_min=m.area_faces.min()) for m in [cad,pr]]
report['delta_plus_mm3']=float((now-orig).volume())
report['delta_minus_mm3']=float((orig-now).volume())
report['ports']=[]
for k,q in ports():
 if k!='trunk':continue
 for j,h in enumerate(q['holes']):
  h=np.array(h);n=np.array(q['normal']);land=pin(4.3,h,n,.01,3.49)
  lost=(orig^land).volume()-(now^land).volume()
  opening=pin(2.85,h,n,5.15,120.)
  volume=(now^opening).volume()
  report['ports'].append(dict(joint=q['joint'],number=j+1,center=h,loss_mm3=float(lost),entry_obstruction_mm3=float(volume)))
print('ports:',max(v['loss_mm3']for v in report['ports']),max(v['entry_obstruction_mm3']for v in report['ports']),flush=True)
report['old_sample']=[]
for j,k in enumerate(keys):
 obj=g.objects[k]
 q=np.array([5.98562842,-8.55119808])*(-1)**j;obj.setTransform(eff(j,*q))
 comp={}
 for tag,part in [('old',trunk),('new',fresh)]:
  res=fcl.CollisionResult();fcl.collide(obj,part,col,res);near,p=distance(obj,part)
  comp[tag]=dict(matches=len(res.contacts),near_mm=near,position=p if not res.contacts else np.array([c.pos for c in res.contacts]))
 print(j,comp);report['old_sample'].append(dict(side=sides[j],input_deg=q,comparison=comp))
save(D/'interface.json',report)

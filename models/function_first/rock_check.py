"""Cross-link intersections on the integrated mod and on the 15-axis reference."""
import sys,itertools
from pathlib import Path
P=Path(__file__).resolve().parent;AH=P.parent/'agile_hardware';sys.path.insert(0,str(AH))
import audit,json,trimesh as tm,numpy as np
def add(g,k,node,mesh):
 if k not in g.names:
  g.names.append(k);g.node=np.r_[g.node,node];g.objects.append(None);g.mid=np.vstack([g.mid,np.zeros(3)]);g.half=np.vstack([g.half,np.zeros(3)])
 i=g.names.index(k);g.node[i]=node
 g.mid[i]=mesh.bounds.mean(axis=0);g.half[i]=mesh.extents*.5
 b=g.fcl.BVHModel();b.beginModel(len(mesh.vertices),len(mesh.faces));b.addSubModel(np.array(mesh.vertices),np.array(mesh.faces,dtype=np.int32));b.endModel()
 g.objects[i]=g.fcl.CollisionObject(b)
 return i
def wheel(p,z,r,y1,y2):
 t=tm.creation.cylinder(r/np.cos(np.pi/96),y2-y1,sections=96)
 return t.apply_transform([[1,0,0,p],[0,0,1,(y1+y2)/2],[0,-1,0,z],[0,0,0,1]])
def init():
 g=audit.CadGuard()
 remove=[g.names.index('skin/'+k)for k in ['eye_ring','lamp_blank','camera_blank']]
 for i,name in enumerate(g.names):
  k=name.split('/')[-1]
  if k in audit.files:
   n=name.replace('skin/','').replace('/','__')
   audit.replace(g,i,audit.files[k],np.array(audit.parts[n]['matrix']))
 g.pairs=g.pairs[~np.isin(g.pairs,remove).any(axis=1)]
 return g,remove
def models():
 g,old=init();o,r=init()
 old.append(g.names.index('neck_pitch/F03_drive_cheek'))
 g.pairs=g.pairs[~np.isin(g.pairs,old).any(axis=1)]
 ids=[add(g,'trunk',0,tm.load(P/'support/rails/trunk.stl'))]
 for k in ['guard','spacers','bolts','head_R']:ids.append(add(g,'skin/head_R' if k=='head_R' else k,9,tm.load(P/'beak/cad'/(k+'.stl'))))
 ids.append(add(g,'neck_front',6,tm.load(P/'gear/cad/neck_front.stl')))
 gears=[add(g,'D',0,tm.load(P/'gear/cad/D.stl')),add(g,'A',0,wheel(52.85902,218.247952,15.6,31.7,39.4)),add(g,'BC',6,tm.util.concatenate([wheel(86.45902,218.247952,20.4,31.65,39.25),wheel(86.45902,218.247952,15.6,39.25,49.65)]))]
 ids.extend(gears)
 for s,j in [('left',3),('right',13)]:
  for k in ['thigh','post_A','post_B','arm','collar']:
   n=s+'_'+k;ids.append(add(g,n,j if k in ['thigh','post_A'] else j+1,tm.load(P/'knee/cad'/(n+'.stl'))))
 skip=set(old)
 pairs=set(map(tuple,g.pairs))
 for i in ids:
  for j in range(len(g.names)):
   if g.node[i]==g.node[j] or j in skip:continue
   if i in gears and j in gears:continue
   if i in gears and (g.names[j].startswith('neck_pitch/') or g.names[j]=='neck_front'):continue
   if g.names[i]=='neck_front' and g.names[j].startswith('neck_pitch/'):continue
   if g.names[i].endswith('_collar') and g.names[j].startswith(g.names[i].split('_')[0]+'_knee/'):continue
   pairs.add(tuple(sorted([i,j])))
 g.pairs=np.array(sorted(pairs))
 return g,o
def main():
 g,o=models()
 t=json.loads((AH.parent/'fit_42/training/model/parameters.json').read_text())
 phases=[]
 for k in g.joint_names[5:10]:
  l,h=t['joints'][k]['joint_range_deg']
  phases.append(np.unique(np.array([l,0,h]) if k=='mouth' else np.r_[np.linspace(l,h,5),0]))
 data=json.loads((P/'tests/rocker_contact.json').read_text())
 groups={'support':np.array([x['pose'][7:] for x in data['poses']]+[data['grip']['qpos'][7:]]),'stand_walk':np.load(P/'tests/rocker.npz')['qpos'][:,7:],'corners':np.array([np.r_[np.zeros(5),np.radians(q),np.zeros(5)] for q in itertools.product(*phases)])}
 report={}
 for label,arr in groups.items():
  hit={};extra=[];n=0
  for j,q in enumerate(arr):
   hs=g.contacts(q)
   if hs:
    n+=1
    if not o.contacts(q):extra.append(j)
    for a,b in hs:hit.setdefault(a+' <> '+b,[]).append(j)
  print(label,len(arr),n,len(extra),list(hit)[:14],flush=True)
  report[label]=dict(sample_count=len(arr),hit_count=n,additional=extra,hits=hit)
  (P/'tests/rock_cad.json').write_text(json.dumps(report,indent=2))
if __name__=='__main__':main()

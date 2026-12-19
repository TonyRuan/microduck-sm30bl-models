"""Independent triangle-mesh clearance and continuous-angle lower bound."""
from build import *
import fcl,csv
def object3(v,f):
 b=fcl.BVHModel();b.beginModel(len(f),len(v));b.addSubModel(np.asarray(v,float),np.asarray(f,np.int32));b.endModel()
 return fcl.CollisionObject(b)
def clearance(a,b,angle):
 M=Rotation.from_euler('y',angle,degrees=True).as_matrix()
 b.setTransform(fcl.Transform(M,center-M@center))
 if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()):return -1.
 return float(fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult()))
def prove(a,b,r,goal=.60):
 # Every point of the moving body travels by at most 2 r sin(h/2) over h radians.
 # At any angle in a closed interval use its midpoint, and h = half the interval.
 stack=[(-54.,87.)];vals=[];samples=[];n=0
 while stack:
  lo,hi=stack.pop();mid=(lo+hi)/2
  gap=clearance(a,b,mid);lower=gap-2*r*np.sin(np.radians(hi-lo)/4)
  samples.append([gap,mid]);n+=1
  if lower>=goal or hi-lo<.01:
   vals.append([lo,hi,gap,lower])
  else:
   stack.extend([(mid,hi),(lo,mid)])
 return dict(n_queries=n,segments=len(vals),r_mm=r,midpoint_min_mm_deg=min(samples),lower_bound_mm=min(x[-1] for x in vals)),vals
def audit():
 path=root/'stock/targets.npz'
 out=dict(target_sha256=sha(path),assemblies={});proof=[];samples=[]
 with np.load(path,allow_pickle=False) as tg:
  out['p5_surface_sig']=str(tg['source_sig'])
  for k in data:
   side=k.split('_')[0];src=root/f'cad/{k}.stl'
   m=tm.load(src);a=object3(m.vertices,m.faces)
   p5=load_stock(k);prev=object3(p5.vertices,p5.faces)
   R=np.linalg.norm((m.vertices-center)[:,[0,2]],axis=1).max()
   assert src.is_file() and sha(src)==json.loads((root/f'{k}.json').read_text())['cad_sha256']
   group={}
   for label in sorted(x[:-2] for x in tg.files if x.startswith(side+'_') and x.endswith('_v')):
    v,f=tg[label+'_v'],tg[label+'_f']; b=object3(v,f)
    # Relative motion can equivalently be evaluated by rotating the bridge about the same line.
    r=min(R,np.linalg.norm((v-center)[:,[0,2]],axis=1).max())
    info,rows=prove(a,b,r)
    proof.extend([[k,label,*q] for q in rows])
    if label in (side+'_hip_pitch/REF_SM30BL_case',side+'_hip_pitch/F01_fixed_saddle'):
     scan=[(t,clearance(a,b,t)) for t in np.linspace(-54,87,1411)]
     info['dense_sample_min_mm']=min(q for t,q in scan)
     info['dense_sample_min_deg']=min(scan,key=lambda x:x[1])[0]
     for angle in [-54,0,30,60,70,75,76,77,78,79,80,81,82,83,84,85,85.5,86,86.1,86.43,86.5,87]:
      old=clearance(prev,b,angle);new=clearance(a,b,angle)
      samples.append([k,label,angle,'collision' if old<0 else round(old,6),round(new,6)])
    group[label]=info
    print(k,label,round(info['lower_bound_mm'],5),info.get('dense_sample_min_mm'),flush=True)
   out['assemblies'][k]=dict(cad_sha256=sha(src),min_lower_bound_mm=min(v['lower_bound_mm'] for v in group.values()),targets=group)
 for file,head,rows in (('proof',['part','other','lo_deg','hi_deg','gap_mid_mm','lower_bound_mm'],proof),('samples',['part','other','angle_deg','P5_mm','P6_mm'],samples)):
  with (root/f'checks/{file}.csv').open('w',newline='') as f:
   w=csv.writer(f);w.writerow(head);w.writerows(rows)
 save(root/'checks/clearance.json',out)
 assert min(e['min_lower_bound_mm'] for e in out['assemblies'].values())>=.5
if __name__=='__main__':
 (root/'checks').mkdir(exist_ok=True);audit()

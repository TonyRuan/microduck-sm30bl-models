from pose import *
import subprocess
def relocate(k,n,tag):
 g=tm.load(source(k));tr=tm.geometry.align_vectors(n,[0,0,-1])
 # Retain long axis near X
 u=tr[:3,0];tr=tm.transformations.rotation_matrix(-np.arctan2(u[1],u[0]),[0,0,1])@tr
 g.apply_transform(tr);tr[:3,3]-=g.bounds[0];g.apply_translation(-g.bounds[0])
 assert g.is_volume and g.body_count==1
 path=D/'tmp'/tag;path.mkdir(exist_ok=True)
 g.export(path/(k+'.stl'));write(path/(k+'.json'),tr)
 m=tm.load(path/(k+'.stl'));assert m.is_volume and m.body_count==1
 print(k,tag,'area',round(abs(section(m)),2),'xyz',m.extents.round(2),flush=True)
 return k,path
def trials():
 for k in ['head_L','head_R','left_yaw_roll','right_yaw_roll','body_L','body_R']:
  m=tm.load(source(k));p=m.convex_hull
  options=[]
  for f in np.argsort(p.area_faces)[-60:]:
   n=p.face_normals[f]
   if abs(n[0])>.45: continue
   z=np.max(n@p.vertices.T)-np.asarray(m.vertices)@n
   face=z[m.faces].mean(1)
   w=np.asarray(m.area_faces@((m.face_normals@n>.6428)*face))
   base=np.sum(m.area_faces*(z[m.faces].max(1)<.12))
   sz=np.ptp(z)
   options.append((np.round(base,1),-w,sz,f,n))
  select=[]
  for opt in sorted(options,reverse=True)+sorted(options,key=lambda v:-v[1]+max(0,160-v[0])*1500):
   if opt[0]<50 or any(opt[-1]@v[-1]>.99 for v in select):continue
   select.append(opt)
   if len(select)>=5:break
  for j,op in enumerate(select):
   print(np.round(op[:3],1),op[-1].round(4),end=' ')
   try:relocate(k,op[-1],f'choice{j}')
   except AssertionError:print('non-manifold',flush=True)
if __name__=='__main__':trials()

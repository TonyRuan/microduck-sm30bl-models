from build import *
def metrics(k):
 prev=tr.load(basefiles[k]);m=tr.load(D/f'cad/{k}.stl')
 cutter=cut(1 if k.startswith('left')else -1)
 mo=solid(prev);mn=solid(m)
 lost=mo^cutter;dm=mesh(lost)
 ports=read(D.parents[2]/f'p2study/layout/d10_x0/{k}.json')['ports']
 f=make(dm.vertices,dm.faces)
 # Radius 3.24 covers the annular bearing land. Depth 3.48 covers its nominal mount thickness.
 distances=[];delta_land=[]
 for c,n,hs in ports:
  for h in hs:
   T=tr.geometry.align_vectors([0,0,1],n);T[:3,3]=h
   pad=md.Manifold.cylinder(3.48,3.24,3.24,72).transform(T[:3])
   b=mesh(pad)
   distances.append(fcl.distance(f,make(b.vertices,b.faces),fcl.DistanceRequest(),fcl.DistanceResult()))
   delta_land.append(abs((mn^pad).volume()-(mo^pad).volume()))
 zcent=tr.proximity.closest_point(prev,m.triangles_center)[1]
 M=np.asarray(read(L/'summary.json')[k]['print_transform'])[:3,:3]
 n=m.face_normals@M.T
 cutfaces=(zcent>.002)
 downs=cutfaces & (n[:,2]<0)
 # angle convention: vertical surfaces are 0 degrees
 ang=np.degrees(np.arcsin(np.clip(-n[downs,2],0,1)))
 return dict(removed_to_lands_mm=distances,delta_land_mm3=delta_land,new_surface_mm2=m.area_faces[cutfaces].sum(),downward_area_mm2=m.area_faces[downs].sum(),max_overhang_from_vertical_deg=ang.max(),exceed50_area_mm2=m.area_faces[downs][ang>50.01].sum(),first_layer_loss_pct=100*(1-read(D/'clearance.json')[k.split('_')[0]][k]['print_first_area_mm2']/read(D/'clearance.json')[k.split('_')[0]][k]['previous_first_area_mm2']))
if __name__=='__main__':
 d={}
 for k in ['left_shin','right_shin']:
  d[k]=metrics(k);print(k,d[k],flush=True)
 save(D/'printcheck.json',d)

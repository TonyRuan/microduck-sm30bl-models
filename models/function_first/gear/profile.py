from train import *
loops={}
for k,v in shapes().items():
 if k=='neck_front':continue
 # slices perpendicular to the shaft
 v.apply_transform([[1,0,0,0],[0,0,1,0],[0,1,0,0],[0,0,0,1]])
 m=M(md.Mesh(np.asarray(v.vertices,np.float32),np.asarray(v.faces,np.uint32)))
 for tag,y in {'A':[('A',34)],'BC':[('B',34),('C',44)],'D':[('D',44)]}[k]:
  loops[tag]=[np.round(p,5).tolist() for p in m.slice(y).to_polygons()]
(D/'profile.json').write_text(json.dumps(loops))
